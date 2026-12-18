#!/usr/bin/env python3
"""
Trajectory logger (ROS1): ownship and intruder from /aircraft_states, whole simulation (every message, ~100 ms).

One CSV row per /aircraft_states message that has the ownship or the intruder:
  own_* / intr_*   : state time, lat, lon, alt, N, E (m, from the ERA20FA021 first point, same frame as PIT_node.py),
                     heading (deg), horizontal speed, vertical speed (NaN when that aircraft is not in the message)
  sep_h_m, sep_v_m : actual (measured) horizontal and vertical separation, both aircraft from the same message
  in_wc, in_nmac   : 1 inside the well-clear / NMAC volume (same limits as the PIT risk log), else 0

Parameters: ~run_tag (file name traj_<tag>_<date>.csv), ~out_dir (default DATA_DIR below),
            ~ownship_id (Aircraft_5), ~intruder_id (Aircraft_4), ~ref_csv (ERA csv for the N/E origin).
"""
import csv
import math
import os
import time

import numpy as np
import pymap3d as pm
import rospy
from af_to_ros_middleware.msg import AircraftStates

DATA_DIR = '/home/negasa/Documents/PIT Training codes and dataset'
REF_CSV = os.path.join(DATA_DIR, 'ERA20FA021_1Hz.csv')

WC_H_M, WC_V_M = 1220.0, 76.0                    # well clear: 4000 ft horizontal AND 500/2 ft vertical
NMAC_H_M, NMAC_V_M = 500 * 0.3048, 100 * 0.3048  # NMAC: 500 ft horizontal AND 200/2 ft vertical

FIELDS = ['t', 'lat', 'lon', 'alt', 'n', 'e', 'heading_deg', 'v_h', 'v_vert']
HEADER = (['wall_time', 'msg'] + [f'own_{f}' for f in FIELDS] + [f'intr_{f}' for f in FIELDS]
          + ['sep_h_m', 'sep_v_m', 'in_wc', 'in_nmac'])


def era_reference(path):
    """First row of the ERA csv (lat, lon deg; PressAlt ft -> m), or None."""
    try:
        with open(path, newline='') as f:
            row = next(csv.DictReader(f))
        return float(row['LatDeg']), float(row['LonDeg']), float(row['PressAlt']) * 0.3048
    except (OSError, KeyError, ValueError, StopIteration):
        return None


class TrajLogger:
    def __init__(self):
        rospy.init_node('traj_logger', anonymous=True)
        tag = str(rospy.get_param('~run_tag', ''))
        out_dir = rospy.get_param('~out_dir', DATA_DIR)
        self.own_id = rospy.get_param('~ownship_id', 'Aircraft_5')
        self.intr_id = rospy.get_param('~intruder_id', 'Aircraft_4')
        self.ref = era_reference(rospy.get_param('~ref_csv', REF_CSV))
        if self.ref is None:
            rospy.logwarn("ERA reference not found: N/E origin = first ownship or intruder position")
        os.makedirs(out_dir, exist_ok=True)
        name = f"traj_{tag}_" if tag else "traj_"
        self.path = os.path.join(out_dir, time.strftime(name + '%Y%m%d_%H%M%S.csv'))
        self.file = open(self.path, 'w', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(HEADER)
        self.n_msg = 0
        self.min_sep = (math.inf, math.nan, math.nan)  # (horizontal, vertical, t), for the shutdown summary
        rospy.on_shutdown(self.close)
        rospy.Subscriber('/aircraft_states', AircraftStates, self.callback, queue_size=1000)
        rospy.loginfo(f"Trajectory log: {self.path} (ownship {self.own_id}, intruder {self.intr_id})")

    def state(self, s):
        if self.ref is None:
            self.ref = (s.lat, s.lon, s.alt)
        n, e, _ = pm.geodetic2ned(s.lat, s.lon, s.alt, *self.ref, deg=True)
        return [s.time.to_sec(), s.lat, s.lon, s.alt, float(n), float(e), s.heading, s.horiz_speed, s.vert_speed]

    def callback(self, msg):
        own = intr = None
        for s in msg.states:
            if s.id == self.own_id:
                own = self.state(s)
            elif s.id == self.intr_id:
                intr = self.state(s)
        if own is None and intr is None:
            return
        self.n_msg += 1
        nan = [math.nan] * len(FIELDS)
        sep = [math.nan, math.nan, '', '']
        if own is not None and intr is not None:
            sh = math.hypot(own[4] - intr[4], own[5] - intr[5])
            sv = abs(own[3] - intr[3])
            sep = [sh, sv, int(sh < WC_H_M and sv < WC_V_M), int(sh < NMAC_H_M and sv < NMAC_V_M)]
            if sh < self.min_sep[0]:
                self.min_sep = (sh, sv, own[0])
        self.writer.writerow([time.time(), self.n_msg] + (own or nan) + (intr or nan) + sep)
        if self.n_msg % 10 == 0:
            self.file.flush()

    def close(self):
        if not self.file.closed:
            self.file.close()
            sh, sv, t = self.min_sep
            rospy.loginfo(f"Trajectory log closed: {self.n_msg} rows, minimum horizontal separation "
                          f"{sh:.0f} m (vertical {sv:.0f} m) at t {t:.1f} s -> {self.path}")


if __name__ == '__main__':
    TrajLogger()
    rospy.spin()
