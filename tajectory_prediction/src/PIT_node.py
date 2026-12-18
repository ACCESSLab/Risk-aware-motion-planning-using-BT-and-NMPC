#!/usr/bin/env python3

import sys
sys.path.insert(0, '/home/negasa/.local/lib/python3.8/site-packages')
import csv
import math
import os
import time
from collections import deque

import numpy as np
import pandas as pd
import joblib
import pymap3d as pm
import torch
import torch.nn as nn
from torch.nn import TransformerEncoder, TransformerEncoderLayer
from scipy.spatial.transform import Rotation as R

import rospy
from af_to_ros_middleware.msg import ChangeFlightPlan, Waypoint, AircraftStates, CreateAircraft, WaypointPassed
from trajectory_prediction.msg import PredictedTrajectory, PredictedState
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Header
from geometry_msgs.msg import Point

# ----------------------------------------------------------------------------------------------------------------------
# Settings
# ----------------------------------------------------------------------------------------------------------------------
DATA_DIR = '/home/negasa/ws_ncatCS/src/ncat/ros_packages/tajectory_prediction/model'
RUN_NAME = 'Up_PIT_CV_E35_rot_roll15_w_CTRA_do03'   # model and scaler from the SAME run
TRAINED_DROPOUT = 0.3      
DECODER_DROPOUT = True     

MODEL_PATH = os.path.join(DATA_DIR, f'best_model_{RUN_NAME}.pth')
SCALER_PATH = os.path.join(DATA_DIR, f'scaler_{RUN_NAME}.gz')
FLIGHT_CSV = os.path.join(DATA_DIR, 'ERA20FA021_1Hz.csv')                         # recorded track (replay of Aircraft_4)

LOOKBACK = 50              # s of history (1 Hz)
HORIZON = 35               # s predicted (1 Hz)
MC_SAMPLES = 30            # MC-dropout samples for the covariance
VEL_FILTER_WINDOW = 2      # moving average of the measured velocity (samples, 1 per second)
START_FIX_FADE_S = 10      # +1 s point moved onto constant velocity, fading to the model's own path at +10 s

SIMULATION_START_MS = 1706043600000     # AgentFly simulation start (configuration)
AIRCRAFT_START_DELAY_S = 10.0           # Aircraft_4 is created this many seconds after the simulation start
T_CREATE = SIMULATION_START_MS / 1000.0 + AIRCRAFT_START_DELAY_S

SEND_TO_AGENTFLY = True    # False: Aircraft_4 keeps the initial ERA plan; prediction goes to the planner and RViz only
ERA_LEAD_S = 3             # ERA point this far ahead (> plan delay, max ~1.1 s seen)

CONFLICT_H_M = 1220.0      # WC violation: horizontal distance below this (4000 ft) AND ...
CONFLICT_V_M = 76.0        # ... altitude difference below this (500/2 ft), at the same time
NMAC_H_M = 500 * 0.3048    # NMAC: horizontal distance below 500 ft AND ...
NMAC_V_M = 100 * 0.3048    # ... altitude difference below 200/2 ft, at the same time
# Risk log: one CSV row per prediction cycle with P(WC)_t and P(NMAC)_t for every horizon step (full precision,
RISK_CSV = os.path.join(DATA_DIR, 'risk_log{tag}_%Y%m%d_%H%M%S.csv')   # '' = no risk log; {tag} = _<~run_tag>
PRED_CSV = os.path.join(DATA_DIR, 'pred_log{tag}_%Y%m%d_%H%M%S.csv')   # '' = off; published mean + raw MC covariance
MC_DROPOUT_P = -1.0        # dropout rate of the MC passes only (~mc_dropout_p); < 0 
COV_CONE = False           # ~cov_cone: True = published covariance x sqrt(linspace(0, 1, H)) (old); False = raw MC covariance
SEED = 0                   # MC-dropout random seed (~seed; < 0 = not fixed): same samples in every run of the ablation
SAMPLES_START_FIX = True   # shift the MC samples by the same start fix as the published path 
SKIP_FIRST = 2             # first predicted points not shown in RViz (+1, +2 s); /prediction gets all points
RVIZ_LINE_WIDTH_M = 10.0

POS = [0, 2, 4]            # model features: [N, V_N, E, V_E, altitude change, V_up]


# Model (same layer names as in training -> state dict loads strictly)

class PositionalEncoding(nn.Module):
    def __init__(self, d_model, max_len=5000):
        super().__init__()
        pe = torch.zeros(max_len, d_model)
        position = torch.arange(0, max_len, dtype=torch.float).unsqueeze(1)
        div_term = torch.exp(torch.arange(0, d_model, 2).float() * (-math.log(10000.0) / d_model))
        pe[:, 0::2] = torch.sin(position * div_term)
        pe[:, 1::2] = torch.cos(position * div_term)
        self.register_buffer('pe', pe.unsqueeze(0))

    def forward(self, x):
        return x + self.pe[:, :x.size(1), :]


class AutoregressiveDecoder(nn.Module):
    def __init__(self, context_dim, output_dim, hidden_dim):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(context_dim + output_dim + 1, hidden_dim), nn.ReLU(),
                                 nn.Linear(hidden_dim, output_dim))

    def forward(self, last_output, context_vector, time_step, mask=None):
        x = torch.cat([last_output, context_vector, time_step], dim=1)
        if mask is None:
            return self.net(x)
        return self.net[2](self.net[1](self.net[0](x)) * mask)      # tied dropout mask after the hidden layer


class TransformerTrajectoryModel(nn.Module):
    """Prediction = constant velocity from the last input velocity + learned correction (scaled, anchor-relative)."""

    def __init__(self, ninput=6, ntoken=3, ninp=64, nhead=4, nhid=128, nlayers=2, dropout=0.2, output_length=HORIZON,
                 decoder_dropout=0.0):
        super().__init__()
        self.decoder_dropout = decoder_dropout                # tied decoder mask rate in MC passes (0 = none)
        self.ninp = ninp
        self.embedding_layer = nn.Linear(ninput, ninp)
        self.pos_encoder = PositionalEncoding(ninp)
        self.encoder_layers = TransformerEncoderLayer(d_model=ninp, nhead=nhead, dim_feedforward=nhid,
                                                      dropout=dropout, activation=nn.ReLU())
        self.transformer_encoder = TransformerEncoder(self.encoder_layers, nlayers)
        self.decoder = AutoregressiveDecoder(ninp, ntoken, nhid)
        self.output_length = output_length
        self._mask = None

    def set_cv_scaler(self, scaler):
        dev = next(self.parameters()).device
        self.cv_pos_scale = torch.tensor(scaler.scale_[[0, 2, 4]], dtype=torch.float32, device=dev)
        self.cv_vel_scale = torch.tensor(scaler.scale_[[1, 3, 5]], dtype=torch.float32, device=dev)
        self.cv_vel_mean = torch.tensor(scaler.mean_[[1, 3, 5]], dtype=torch.float32, device=dev)

    def forward(self, x, t, mc_dropout=False):
        src = self.pos_encoder(self.embedding_layer(x) * math.sqrt(self.ninp))
        n = x.size(1)
        if self._mask is None or self._mask.size(0) != n or self._mask.device != x.device:   # built once
            m = torch.triu(torch.ones(n, n, device=x.device)) == 1
            self._mask = m.float().masked_fill(m == 0, float('-inf')).masked_fill(m == 1, 0.0)
        if mc_dropout:
            for layer in self.transformer_encoder.layers:
                layer.train()
        context = self.transformer_encoder(src.transpose(0, 1), self._mask).transpose(0, 1).mean(dim=1)
        out = x[:, -1, POS]                                   # decoder starts from the last history position
        mask = None
        if mc_dropout and self.decoder_dropout > 0:           # one mask per sample, same at every horizon step
            keep = torch.full((x.size(0), self.decoder.net[0].out_features), 1.0 - self.decoder_dropout,
                              device=x.device)
            mask = torch.bernoulli(keep) / (1.0 - self.decoder_dropout)
        outs = []
        for i in range(self.output_length):
            out = self.decoder(out, context, t[:, i, :], mask)
            outs.append(out)
        correction = torch.stack(outs, dim=1)
        v_last = x[:, -1, [1, 3, 5]] * self.cv_vel_scale + self.cv_vel_mean
        return v_last.unsqueeze(1) * (t + 1.0) / self.cv_pos_scale + correction



# numpy helpers

def aircraft_at_times(times, t0, p0, v0, wps):
    """Aircraft_5 position [N, E, alt] at the absolute times `times` (s).
    t0, p0 [N, E, alt], v0 [V_N, V_E, V_up]: its latest state. wps (M, 4) [N, E, alt, t_abs or nan]: remaining waypoints.
      all waypoints timed (increasing, after t0) -> interpolated in time; after the last one: last segment's velocity
      otherwise (untimed)                        -> flown along the waypoint path at the current speed; then straight on
      no waypoints                               -> constant velocity
    Returns (positions (H, 3), source text)."""
    times = np.asarray(times, float)
    p0 = np.asarray(p0, float)
    v0 = np.asarray(v0, float)
    if wps is None or len(wps) == 0:
        return p0 + (times - t0)[:, None] * v0, "constant velocity"
    pts = np.vstack([p0, wps[:, :3]])
    knots = np.r_[t0, wps[:, 3]]
    if np.all(np.isfinite(knots)) and np.all(np.diff(knots) > 0):
        out = np.column_stack([np.interp(times, knots, pts[:, c]) for c in range(3)])
        late = times > knots[-1]
        if late.any():
            v_last = (pts[-1] - pts[-2]) / (knots[-1] - knots[-2])
            out[late] = pts[-1] + (times[late] - knots[-1])[:, None] * v_last
        return out, "timed waypoints"
    seg = np.diff(pts, axis=0)
    keep = np.r_[True, np.linalg.norm(seg, axis=1) > 0.1]               # drop repeated points
    pts = pts[keep]
    if len(pts) < 2:
        return p0 + (times - t0)[:, None] * v0, "constant velocity"
    seg = np.diff(pts, axis=0)
    seg_len = np.linalg.norm(seg, axis=1)
    cum = np.r_[0.0, np.cumsum(seg_len)]
    speed = float(np.linalg.norm(v0))
    s = speed * (times - t0)                                           # distance flown along the path
    out = np.column_stack([np.interp(s, cum, pts[:, c]) for c in range(3)])
    late = s > cum[-1]
    if late.any():
        out[late] = pts[-1] + (s[late] - cum[-1])[:, None] * (seg[-1] / seg_len[-1])
    return out, f"untimed waypoints at {speed:.1f} m/s"


def risk_header(horizon):
    cols = ['t_abs', 't_rel', 'ownship_source', 'ownship_state_age_s',
            'p_any_wc', 'p_max_wc', 'first_k_wc', 'p_any_nmac', 'p_max_nmac', 'first_k_nmac',
            'cpa_h_median_m', 'cpa_h_min_m', 'cpa_k_at_min_s', 'cpa_v_at_min_m']
    return cols + [f'p_wc_{k}' for k in range(1, horizon + 1)] + [f'p_nmac_{k}' for k in range(1, horizon + 1)]


def risk_row(t_abs, t_rel, source, age, c_wc, c_nm):
    """One CSV row: P(any) within the horizon, max_t P_t, first step with P > 0, closest approach, P_t per step."""
    worst = int(np.argmin(c_wc['cpa_h']))
    fk = lambda c: c['first_k'] if c['first_k'] else ''
    return ([f'{t_abs:.3f}', f'{t_rel:.3f}', source, f'{age:.3f}',
             f"{c_wc['p_any']:.6f}", f"{float(np.max(c_wc['p_k'])):.6f}", fk(c_wc),
             f"{c_nm['p_any']:.6f}", f"{float(np.max(c_nm['p_k'])):.6f}", fk(c_nm),
             f"{float(np.median(c_wc['cpa_h'])):.2f}", f"{c_wc['cpa_h'][worst]:.2f}", int(c_wc['cpa_k'][worst]),
             f"{c_wc['cpa_v'][worst]:.2f}"]
            + [f'{p:.6f}' for p in c_wc['p_k']] + [f'{p:.6f}' for p in c_nm['p_k']])


def conflict_stats(samples, other, h_max, v_max):
    """samples (S, H, 3) and other (H, 3), [N, E, alt] at the same times (+1 .. +H s).
    Per sample and step: horizontal distance (N/E) and altitude difference; conflict if both are below the limits."""
    d = samples - other[None]
    dh = np.hypot(d[..., 0], d[..., 1])
    dv = np.abs(d[..., 2])
    conflict = (dh < h_max) & (dv < v_max)                             # (S, H)
    p_k = conflict.mean(axis=0)                                        # probability per step
    p_any = float(conflict.any(axis=1).mean())                         # probability of a conflict within H s
    k_cpa = dh.argmin(axis=1)                                          # closest horizontal approach per sample
    s = np.arange(len(samples))
    return {'p_any': p_any, 'p_k': p_k,
            'first_k': int(np.argmax(p_k > 0)) + 1 if p_any > 0 else None,
            'cpa_h': dh[s, k_cpa], 'cpa_v': dv[s, k_cpa], 'cpa_k': k_cpa + 1}


def sample_covariance(samples):
    """samples (S, H, 3) -> (H, 3, 3), same as np.cov(samples[:, k], rowvar=False) for every k."""
    c = samples - samples.mean(axis=0, keepdims=True)
    return np.einsum('ski,skj->kij', c, c) / (samples.shape[0] - 1)


def start_fix(traj, p_now, v_now, fade_s):
    """Move the +1 s point onto p_now + v_now; the shift fades linearly to 0 at +fade_s s. traj (H, 3)."""
    k = np.arange(1, len(traj) + 1, dtype=float)
    w = np.clip(1.0 - (k - 1.0) / max(fade_s - 1.0, 1.0), 0.0, 1.0)
    offset = traj[0] - (p_now + v_now)
    return traj - w[:, None] * offset, offset



# Node
class FlightPredictionPublisher:
    def __init__(self):
        rospy.init_node('flight_prediction_publisher', anonymous=True)
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        run_tag = str(rospy.get_param('~run_tag', ''))
        self.run_tag = run_tag
        self.risk_csv = time.strftime(RISK_CSV.format(tag=f'_{run_tag}' if run_tag else '')) if RISK_CSV else ''
        self.pred_csv = time.strftime(PRED_CSV.format(tag=f'_{run_tag}' if run_tag else '')) if PRED_CSV else ''
        seed = int(rospy.get_param('~seed', SEED))
        if seed >= 0:                                 # before the model is built and warmed up
            np.random.seed(seed)
            torch.manual_seed(seed)                   # CPU and all GPUs
            rospy.loginfo(f"Random seed {seed} (MC dropout)")

        self.load_era()
        if not self.load_model():
            return

        # 1 Hz state
        self.features = deque(maxlen=LOOKBACK)        # model input rows [N, V_N, E, V_E, alt change, V_up]
        self.track = deque(maxlen=500)                # flown track for RViz (E, N, Up)
        self.vel_hist = deque(maxlen=VEL_FILTER_WINDOW)
        self.last_t = None
        self.last_pos = None
        self.a5_state = None                          # Aircraft_5 latest state: (t, [N, E, alt], [V_N, V_E, V_up])
        self.a5_wps = None                            # Aircraft_5 remaining waypoints (M, 4): N, E, alt, t_abs or nan
        self.a5_offset_logged = False
        self.started = False
        self.risk_file = None                         # risk CSV, opened at the first row
        self.risk_writer = None
        self.pred_file = None                         # prediction CSV (calibration check), opened at the first row
        self.pred_writer = None
        rospy.on_shutdown(self.close_risk_log)

        self.pub_plan = rospy.Publisher('/change_fp', ChangeFlightPlan, queue_size=10)
        self.pub_planning = rospy.Publisher('/prediction', PredictedTrajectory, queue_size=10)
        self.pub_viz = rospy.Publisher('/viz_trajectory', MarkerArray, queue_size=10)
        self.pub_create = rospy.Publisher('/create_aircraft', CreateAircraft, queue_size=10)
        rospy.Subscriber('/aircraft_states', AircraftStates, self.state_callback, queue_size=100)
        rospy.Subscriber('/wp_passed', WaypointPassed, self.other_aircraft_callback)
        rospy.Timer(rospy.Duration(0.1), self.create_aircraft, oneshot=True)
        rospy.loginfo(f"Flight prediction node ready ({self.device})")

    # --- start-up ---------------------------------------------------------------------------------------------------
    def load_era(self):
        """ERA20FA021 resampled to 1 s: self.era_t (s from the first row), self.era_ned (N, E, Down), reference point."""
        df = pd.read_csv(FLIGHT_CSV)
        t = df['time(s)'].to_numpy(float)
        t_new = np.arange(t[0], t[-1] + 1e-9, 1.0)
        lat = np.interp(t_new, t, df['LatDeg'].to_numpy(float))
        lon = np.interp(t_new, t, df['LonDeg'].to_numpy(float))
        alt = np.interp(t_new, t, df['PressAlt'].to_numpy(float) * 0.3048)
        self.ref_lat, self.ref_lon, self.ref_alt = float(lat[0]), float(lon[0]), float(alt[0])
        self.era_lla = np.c_[lat, lon, alt]
        self.era_ned = np.c_[pm.geodetic2ned(lat, lon, alt, self.ref_lat, self.ref_lon, self.ref_alt, deg=True)]
        self.era_t = t_new - t_new[0]

    def load_model(self):
        for path in (MODEL_PATH, SCALER_PATH):
            if not os.path.isfile(path):
                rospy.logerr(f"File not found: {path}")
                rospy.signal_shutdown("model / scaler missing")
                return False
        self.scaler = joblib.load(SCALER_PATH)
        self.model = TransformerTrajectoryModel(dropout=TRAINED_DROPOUT,
                                                decoder_dropout=TRAINED_DROPOUT if DECODER_DROPOUT else 0.0).to(self.device)
        self.model.load_state_dict(torch.load(MODEL_PATH, map_location=self.device))
        self.model.set_cv_scaler(self.scaler)
        self.model.eval()
        t = torch.arange(HORIZON, dtype=torch.float32, device=self.device).view(1, HORIZON, 1)
        self.t_det = t
        self.t_mc = t.repeat(MC_SAMPLES, 1, 1)
        self.cov_cone = bool(rospy.get_param('~cov_cone', COV_CONE))
        rospy.loginfo(f"Published covariance: {'raw x cone' if self.cov_cone else 'raw MC (no cone)'}")
        p = float(rospy.get_param('~mc_dropout_p', MC_DROPOUT_P))
        self.mc_p = self.set_mc_dropout(p) if p >= 0 else TRAINED_DROPOUT
        rospy.loginfo(f"MC dropout rate {self.mc_p} ({'set' if p >= 0 else 'as trained'})")
        self.run_model(np.zeros((LOOKBACK, 6)))                        # warm-up: first real cycle at full speed
        rospy.loginfo(f"Loaded {os.path.basename(MODEL_PATH)} + {os.path.basename(SCALER_PATH)}")
        return True

    def set_mc_dropout(self, p):
        """Dropout rate of every dropout in the encoder (feed-forward, residual, attention). Only active in the MC passes
        (the deterministic pass runs in eval mode, dropout off). Weights unchanged."""
        for layer in self.model.transformer_encoder.layers:
            for m in layer.modules():
                if isinstance(m, nn.Dropout):
                    m.p = p
            layer.self_attn.dropout = p
        if DECODER_DROPOUT:
            self.model.decoder_dropout = p                    # tied decoder mask, same rate
        return p

    def create_aircraft(self, _event):
        """Aircraft_4 with the whole ERA track as its plan (one timed waypoint per second, counted from creation)."""
        msg = CreateAircraft()
        msg.id = "Aircraft_4"
        msg.type = "MidSizeFixedWingDrone"
        msg.time = rospy.Time.from_sec(T_CREATE)
        for i, (la, lo, al) in enumerate(self.era_lla):
            wp = Waypoint()
            wp.name = f"Interim_{i}"           # "Interim_" prefix: the middleware's callbackWaypointPassed returns early
            wp.lat, wp.lon, wp.alt = float(la), float(lo), float(al)
            wp.relativeTime = rospy.Time.from_sec(float(self.era_t[i]))
            wp.hasRelativeTime = True
            msg.waypoints.append(wp)
        self.pub_create.publish(msg)
        rospy.loginfo(f"Created Aircraft_4 at {T_CREATE:.1f} s with {len(msg.waypoints)} ERA waypoints")

    # --- callbacks --------------------------------------------------------------------------------------------------
    def other_aircraft_callback(self, msg):
        """Aircraft_5's remaining (future) waypoints -> (M, 4) [N, E, alt, absolute time or nan if untimed]."""
        if msg.id != "Aircraft_5":
            return
        if not msg.remaining:
            self.a5_wps = None
            return
        lat = np.array([w.lat for w in msg.remaining])
        lon = np.array([w.lon for w in msg.remaining])
        alt = np.array([w.alt for w in msg.remaining])
        t = np.array([w.relativeTime.to_sec() if w.hasRelativeTime else np.nan for w in msg.remaining])
        n, e, _ = pm.geodetic2ned(lat, lon, alt, self.ref_lat, self.ref_lon, self.ref_alt, deg=True)
        self.a5_wps = np.c_[n, e, alt, t]

    def state_callback(self, msg):
        s = s5 = None
        for st in msg.states:
            if st.id == "Aircraft_4":
                s = st
            elif st.id == "Aircraft_5":
                s5 = st
        if s5 is not None:                                             # latest Aircraft_5 state (every message)
            v5 = self.velocity_from_state(s5)
            if v5 is not None:
                n, e, _ = pm.geodetic2ned(s5.lat, s5.lon, s5.alt, self.ref_lat, self.ref_lon, self.ref_alt, deg=True)
                self.a5_state = (s5.time.to_sec(), np.array([n, e, s5.alt]), v5)
        if s is None:
            return
        if s5 is not None and not self.a5_offset_logged:               # clock check: both stamps, same message
            self.a5_offset_logged = True
            dt = s5.time.to_sec() - s.time.to_sec()
            (rospy.logwarn if abs(dt) > 0.5 else rospy.loginfo)(
                f"Clock check: Aircraft_5 stamp - Aircraft_4 stamp = {dt:+.2f} s (same message)")
        t = s.time.to_sec()
        if self.last_t is not None and t - self.last_t < 1.0:          # 1 Hz, as in training
            return
        pos = np.array(pm.geodetic2ned(s.lat, s.lon, s.alt, self.ref_lat, self.ref_lon, self.ref_alt, deg=True))
        vel = self.velocity_from_state(s)                              # [V_N, V_E, V_up]
        if vel is None:                                                # fallback: from the last two positions
            if self.last_pos is None:
                self.last_t, self.last_pos = t, pos
                return
            vel = (pos - self.last_pos) / (t - self.last_t)
            vel[2] = -vel[2]
        self.last_t, self.last_pos = t, pos
        self.vel_hist.append(vel)
        v = np.mean(self.vel_hist, axis=0)                             # moving average

        self.features.append([pos[0], v[0], pos[1], v[1], s.alt - self.ref_alt, v[2]])
        self.track.append((pos[1], pos[0], -pos[2]))
        if len(self.features) == LOOKBACK:
            if not self.started:
                self.started = True
                rospy.loginfo("Prediction started")
            self.predict_and_publish(t, np.array([pos[0], pos[1], -pos[2]]), v)

    @staticmethod
    def velocity_from_state(s):
        """AgentFly heading (deg, clockwise from north), horiz_speed, vert_speed (+ up) -> [V_N, V_E, V_up]."""
        if not all(math.isfinite(x) for x in (s.heading, s.horiz_speed, s.vert_speed)):
            return None
        h = math.radians(s.heading)
        return np.array([s.horiz_speed * math.cos(h), s.horiz_speed * math.sin(h), s.vert_speed])

    # --- prediction -------------------------------------------------------------------------------------------------
    def run_model(self, window):
        """window (LOOKBACK, 6) physical units -> deterministic path (H, 3), MC samples (S, H, 3), both [N, E, NED Up],
        and the MC samples as [N, E, altitude] (S, H, 3) for the conflict check. Metres."""
        scaled = self.scaler.transform(window)
        anchor = scaled[-1, POS].copy()
        scaled[:, POS] -= anchor                                       # positions relative to the last one
        x = torch.as_tensor(scaled, dtype=torch.float32, device=self.device).unsqueeze(0)
        with torch.inference_mode():
            det = self.model(x, self.t_det)                            # dropout off
            mc = self.model(x.repeat(MC_SAMPLES, 1, 1), self.t_mc, mc_dropout=True)   # 30 samples in one pass
            self.model.eval()
            out = torch.cat([det, mc], dim=0).cpu().numpy()            # (1 + S, H, 3), scaled
        n = out.shape[0] * HORIZON
        dummy = np.zeros((n, window.shape[1]))
        dummy[:, POS] = out.reshape(n, 3) + anchor
        pos = self.scaler.inverse_transform(dummy)[:, POS].reshape(out.shape)   # N, E, altitude change
        samples_alt = pos[1:].copy()
        samples_alt[..., 2] += self.ref_alt                            # altitude (m)
        pos[..., 2] = self.alt_change_to_ned_up(pos[..., 0], pos[..., 1], pos[..., 2])
        return pos[0], pos[1:], samples_alt

    def alt_change_to_ned_up(self, north, east, alt_change):
        """Altitude change from the reference -> NED Up (-down) at the same north/east."""
        down = -alt_change
        for _ in range(3):
            lat, lon, _ = pm.ned2geodetic(north, east, down, self.ref_lat, self.ref_lon, self.ref_alt, deg=True)
            _, _, down = pm.geodetic2ned(lat, lon, self.ref_alt + alt_change, self.ref_lat, self.ref_lon,
                                         self.ref_alt, deg=True)
        return -np.asarray(down)

    def ned_up_to_lla(self, pts):
        """(..., 3) [N, E, Up] -> (..., 3) [lat, lon, alt]."""
        lat, lon, alt = pm.ned2geodetic(pts[..., 0], pts[..., 1], -pts[..., 2],
                                        self.ref_lat, self.ref_lon, self.ref_alt, deg=True)
        return np.stack([lat, lon, alt], axis=-1)

    def predict_and_publish(self, t_abs, p_now, v_now):
        t0 = time.perf_counter()
        det, samples, samples_alt = self.run_model(np.asarray(self.features, dtype=np.float64))
        t_model = time.perf_counter() - t0

        traj, offset = start_fix(det, p_now, v_now, START_FIX_FADE_S)  # (H, 3) N, E, Up
        cov = sample_covariance(samples)                               # raw MC covariance (N, E, Up)
        if self.cov_cone:
            cov = cov * np.sqrt(np.linspace(0, 1, HORIZON))[:, None, None]   # old cone scaling
        if SAMPLES_START_FIX:                                          # same shift for every sample
            samples_alt = samples_alt - (traj - det)[None]
        self.log_conflict(t_abs, samples_alt)
        self.write_prediction(t_abs, traj, samples_alt)

        plan_info = self.publish_replay_display(t_abs, traj, p_now, v_now) if SEND_TO_AGENTFLY else "not sent"
        self.publish_planning(traj, cov, t_abs + 1.0)         # all points; stamp = time of the first (+1 s)
        self.publish_visualization(traj[SKIP_FIRST:], cov[SKIP_FIRST:])

        rospy.loginfo(f"t {t_abs - T_CREATE:.1f} s | {np.linalg.norm(v_now):.1f} m/s | plan: {plan_info} | "
                      f"cycle {1000 * (time.perf_counter() - t0):.0f} ms (model {1000 * t_model:.0f} ms)")

    def log_conflict(self, t_abs, samples_alt):
        """Aircraft_4 MC samples vs Aircraft_5, both at the absolute times t_abs + 1 .. t_abs + H s. Log only."""
        if self.a5_state is None:
            rospy.loginfo_throttle(10, "No Aircraft_5 state yet; skipping conflict probability.")
            return
        t5, p5, v5 = self.a5_state
        times = t_abs + np.arange(1, HORIZON + 1, dtype=float)
        a5, source = aircraft_at_times(times, t5, p5, v5, self.a5_wps)
        c = conflict_stats(samples_alt, a5, CONFLICT_H_M, CONFLICT_V_M)          # WC violation
        c_nm = conflict_stats(samples_alt, a5, NMAC_H_M, NMAC_V_M)              # NMAC
        self.write_risk_row(t_abs, source, t_abs - t5, c, c_nm)
        worst = int(np.argmin(c['cpa_h']))
        rospy.loginfo(
            f"Conflict: P(WC within {HORIZON} s) {c['p_any']:.2f}, P(NMAC) {c_nm['p_any']:.2f}"
            f" | first P>0 at {'+%d s' % c['first_k'] if c['first_k'] else '-'}"
            f" | closest approach (horizontal) median {np.median(c['cpa_h']):.0f} m,"
            f" min {c['cpa_h'][worst]:.0f} m at +{c['cpa_k'][worst]} s (vertical {c['cpa_v'][worst]:.0f} m)"
            f" | Aircraft_5: {source}, state age {t_abs - t5:+.1f} s")
        if c['p_any'] > 0:
            rospy.loginfo("P per step (+1..+%d s): %s" % (HORIZON, " ".join(f"{p:.2f}" for p in c['p_k'])))

    def write_risk_row(self, t_abs, source, age, c_wc, c_nm):
        if not self.risk_csv:
            return
        try:
            if self.risk_writer is None:
                self.risk_file = open(self.risk_csv, 'w', newline='')
                self.risk_writer = csv.writer(self.risk_file)
                self.risk_writer.writerow(risk_header(HORIZON))
                rospy.loginfo(f"Risk log: {self.risk_csv}")
            self.risk_writer.writerow(risk_row(t_abs, t_abs - T_CREATE, source, age, c_wc, c_nm))
            self.risk_file.flush()
        except OSError as e:
            rospy.logwarn_throttle(30, f"Risk log not written: {e}")

    def write_prediction(self, t_abs, traj, samples_alt):
        """One row per horizon step: published mean (N, E, altitude) and the RAW MC sample covariance in [N, E, alt]
        (no cone factor; cone = the factor the published covariance gets). For the calibration check only."""
        if not self.pred_csv:
            return
        try:
            if self.pred_writer is None:
                self.pred_file = open(self.pred_csv, 'w', newline='')
                self.pred_writer = csv.writer(self.pred_file)
                self.pred_writer.writerow(['t_abs', 't_rel', 'k', 't_pred', 'mean_n', 'mean_e', 'mean_alt',
                                           'c_nn', 'c_ne', 'c_na', 'c_ee', 'c_ea', 'c_aa', 'cone', 'mc_p'])
                rospy.loginfo(f"Prediction log: {self.pred_csv}")
            alt = self.ned_up_to_lla(traj)[:, 2]                       # published mean as altitude (m)
            cov = sample_covariance(samples_alt)                         # (H, 3, 3), raw
            cone = np.sqrt(np.linspace(0, 1, HORIZON))                   # same factor as the published covariance
            for k in range(HORIZON):
                c = cov[k]
                self.pred_writer.writerow([repr(t_abs), round(t_abs - T_CREATE, 3), k + 1, repr(t_abs + k + 1),
                                           traj[k, 0], traj[k, 1], alt[k], c[0, 0], c[0, 1], c[0, 2], c[1, 1],
                                           c[1, 2], c[2, 2], cone[k], self.mc_p])
            self.pred_file.flush()
        except OSError as e:
            rospy.logwarn_throttle(30, f"Prediction log not written: {e}")

    def close_risk_log(self):
        for f in (self.risk_file, self.pred_file):
            if f is not None:
                f.close()

    # --- publishing -------------------------------------------------------------------------------------------------
    def publish_replay_display(self, t_abs, traj, p_now, v_now):
        """Aircraft_4 plan: [ERA point at t + ERA_LEAD_S (timed)] + [predicted points +L+1..+H s (untimed, display)]."""
        t_rel = t_abs - T_CREATE
        L = int(ERA_LEAD_S)
        if t_rel + L > self.era_t[-1]:
            rospy.logwarn_throttle(10, "End of the ERA recording reached, no new plans")
            return "end of ERA"
        era = np.array([np.interp(t_rel + L, self.era_t, self.era_ned[:, c]) for c in range(3)])   # N, E, Down
        era_up = np.array([era[0], era[1], -era[2]])
        steps = np.arange(L + 1, HORIZON + 1)
        lla = self.ned_up_to_lla(np.vstack([era_up, traj[steps - 1]]))

        msg = ChangeFlightPlan()
        msg.id = "Aircraft_4"
        for i, (la, lo, al) in enumerate(lla):
            wp = Waypoint()
            wp.name = "Interim_era" if i == 0 else f"Interim_pred_{i - 1}"
            wp.lat, wp.lon, wp.alt = float(la), float(lo), float(al)
            wp.relativeTime = rospy.Time.from_sec(t_abs + (L if i == 0 else float(steps[i - 1])))   # absolute time
            wp.hasRelativeTime = (i == 0)
            msg.waypoints.append(wp)
        self.pub_plan.publish(msg)

        d = era_up - p_now
        return (f"ERA +{L} s {np.linalg.norm(d):.0f} m {'ahead' if d @ v_now > 0 else 'BEHIND'}, "
                f"{len(steps)} display points")

    def publish_planning(self, traj, cov_neu, t_first):
        """Mean path in lat/lon/alt and covariance (NEU, m^2) transformed to (deg, deg, m) with the local Jacobian."""
        lla = self.ned_up_to_lla(traj)
        n, e, dn = traj[:, 0], traj[:, 1], -traj[:, 2]
        h = 1.0                                                        # m, central differences
        cols = []
        for dvec in np.eye(3):
            p = np.stack(pm.ned2geodetic(n + h * dvec[0], e + h * dvec[1], dn + h * dvec[2],
                                         self.ref_lat, self.ref_lon, self.ref_alt, deg=True), axis=-1)
            m = np.stack(pm.ned2geodetic(n - h * dvec[0], e - h * dvec[1], dn - h * dvec[2],
                                         self.ref_lat, self.ref_lon, self.ref_alt, deg=True), axis=-1)
            cols.append((p - m) / (2 * h))
        J = np.stack(cols, axis=-1)                                    # (H, 3, 3): d(lat, lon, alt) / d(N, E, D)
        flip = np.diag([1.0, 1.0, -1.0])                               # NEU -> NED
        cov_geo = J @ (flip @ cov_neu @ flip) @ np.transpose(J, (0, 2, 1))

        msg = PredictedTrajectory()
        msg.header.stamp = rospy.Time.from_sec(t_first)        # time of trajectory[0]; points 1 s apart (MPC aligns)
        msg.header.frame_id = "map"
        for (la, lo, al), c in zip(lla, cov_geo):
            st = PredictedState()
            st.mean.x, st.mean.y, st.mean.z = float(la), float(lo), float(al)
            st.covariance = c.flatten().tolist()
            msg.trajectory.append(st)
        self.pub_planning.publish(msg)

    def publish_visualization(self, traj, cov_neu):
        """RViz (x = East, y = North, z = Up): predicted path, flown track, 95 % covariance ellipsoids."""
        header = Header(stamp=rospy.Time.now(), frame_id="map")
        markers = MarkerArray()

        path = self.line_marker(header, "mean_trajectory", (0.0, 1.0, 0.0, 1.0))
        path.points = [Point(x=float(p[1]), y=float(p[0]), z=float(p[2])) for p in traj]
        markers.markers.append(path)

        if len(self.track) > 1:
            track = self.line_marker(header, "flown_track", (1.0, 1.0, 1.0, 0.9))
            track.points = [Point(x=float(e), y=float(n), z=float(u)) for e, n, u in self.track]
            markers.markers.append(track)

        cov_enu = cov_neu[:, [1, 0, 2]][:, :, [1, 0, 2]]               # same axes as the markers (x = East)
        evals, evecs = np.linalg.eigh(cov_enu)                         # ascending
        evals, evecs = evals[:, ::-1], evecs[:, :, ::-1]               # largest first
        evecs[np.linalg.det(evecs) < 0, :, 2] *= -1                    # proper rotations only
        quats = R.from_matrix(evecs).as_quat()                         # [x, y, z, w]
        scales = 1.96 * 2.0 * np.sqrt(np.abs(evals))
        for i, (p, q, sc) in enumerate(zip(traj, quats, scales)):
            mk = Marker(header=header, ns="covariance", id=i + 1, type=Marker.SPHERE, action=Marker.ADD)
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = float(p[1]), float(p[0]), float(p[2])
            mk.pose.orientation.x, mk.pose.orientation.y, mk.pose.orientation.z, mk.pose.orientation.w = map(float, q)
            mk.scale.x, mk.scale.y, mk.scale.z = map(float, sc)
            mk.color.r, mk.color.a = 1.0, 0.3
            markers.markers.append(mk)
        self.pub_viz.publish(markers)

    @staticmethod
    def line_marker(header, ns, rgba):
        mk = Marker(header=header, ns=ns, id=0, type=Marker.LINE_STRIP, action=Marker.ADD)
        mk.pose.orientation.w = 1.0
        mk.scale.x = RVIZ_LINE_WIDTH_M
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = rgba
        return mk


if __name__ == '__main__':
    try:
        FlightPredictionPublisher()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
