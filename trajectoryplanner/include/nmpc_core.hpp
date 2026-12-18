// nmpc_core.hpp - closed-loop NMPC for collision avoidance, Used by optimal_node.cpp.

#pragma once
#include <casadi/casadi.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

namespace nmpc {

// WGS-84 geodesy (same results as pymap3d / navpy)
namespace geo {
constexpr double kA = 6378137.0;
constexpr double kF = 1.0 / 298.257223563;
constexpr double kE2 = kF * (2.0 - kF);
constexpr double kDeg = M_PI / 180.0;

inline void geodeticToEcef(double lat_deg, double lon_deg, double h, double& x, double& y, double& z) {
  const double sl = std::sin(lat_deg * kDeg), cl = std::cos(lat_deg * kDeg);
  const double so = std::sin(lon_deg * kDeg), co = std::cos(lon_deg * kDeg);
  const double n = kA / std::sqrt(1.0 - kE2 * sl * sl);
  x = (n + h) * cl * co;
  y = (n + h) * cl * so;
  z = (n * (1.0 - kE2) + h) * sl;
}

inline void ecefToGeodetic(double x, double y, double z, double& lat_deg, double& lon_deg, double& h) {
  const double p = std::hypot(x, y);
  double lat = std::atan2(z, p * (1.0 - kE2));
  for (int i = 0; i < 6; ++i) {                           // converges to < 1e-12 rad near the surface
    const double sl = std::sin(lat);
    const double n = kA / std::sqrt(1.0 - kE2 * sl * sl);
    h = p / std::cos(lat) - n;
    lat = std::atan2(z, p * (1.0 - kE2 * n / (n + h)));
  }
  const double sl = std::sin(lat);
  h = p / std::cos(lat) - kA / std::sqrt(1.0 - kE2 * sl * sl);
  lat_deg = lat / kDeg;
  lon_deg = std::atan2(y, x) / kDeg;
}

// Local NED frame at (lat0, lon0, h0)
struct LocalFrame {
  double x0{}, y0{}, z0{}, sl{}, cl{}, so{}, co{};
  LocalFrame() = default;
  LocalFrame(double lat0, double lon0, double h0) {
    geodeticToEcef(lat0, lon0, h0, x0, y0, z0);
    sl = std::sin(lat0 * kDeg); cl = std::cos(lat0 * kDeg);
    so = std::sin(lon0 * kDeg); co = std::cos(lon0 * kDeg);
  }
  void toNed(double lat, double lon, double h, double& n, double& e, double& d) const {
    double x, y, z;
    geodeticToEcef(lat, lon, h, x, y, z);
    const double dx = x - x0, dy = y - y0, dz = z - z0;
    e = -so * dx + co * dy;
    n = -sl * co * dx - sl * so * dy + cl * dz;
    d = -(cl * co * dx + cl * so * dy + sl * dz);
  }
  void toGeodetic(double n, double e, double d, double& lat, double& lon, double& h) const {
    const double u = -d;
    const double dx = -so * e - sl * co * n + cl * co * u;
    const double dy = co * e - sl * so * n + cl * so * u;
    const double dz = cl * n + sl * u;
    ecefToGeodetic(x0 + dx, y0 + dy, z0 + dz, lat, lon, h);
  }
};

inline double haversine(double lat1, double lon1, double alt1, double lat2, double lon2, double alt2) {
  const double p1 = lat1 * kDeg, p2 = lat2 * kDeg;
  const double s1 = std::sin((p2 - p1) / 2.0), s2 = std::sin((lon2 - lon1) * kDeg / 2.0);
  const double c = 2.0 * std::asin(std::sqrt(s1 * s1 + std::cos(p1) * std::cos(p2) * s2 * s2));
  return std::hypot(6371009.0 * c, alt2 - alt1);
}
}  // namespace geo

// Problem constants
constexpr int N = 15;                         // horizon (steps): 15 s tactical horizon
constexpr int NX = 4, NU = 2;
constexpr double T = 1.0;                     // s
constexpr double kPhiMax = M_PI / 6.0;        // roll command and roll state limit
constexpr double kMahalanobisMin = 5.991;     // chi2(2), 95 %
constexpr double kMaxSolveS = 0.5;            // Ipopt CPU-time limit per solve (closed loop: keep the cycle short)

using State = std::array<double, NX>;
using Control = std::array<double, NU>;

// One prediction point from /prediction: mean [lat, lon, alt] and covariance (row-major 3x3, lat/lon/alt units)
struct PredPoint {
  double lat, lon, alt;
  std::array<double, 9> cov;
};

// How the avoidance ellipses are built and which prediction points each stage is checked against
struct AvoidSettings {
  double inflation_std_m = 4000.0 * 0.3048 / 3.0;   // added std (m) in every direction (4000 ft at 3 sigma)
  bool use_pred_cov = true;                          // false: deterministic prediction (circle from the inflation)
  int window_s = 0;                                  // 0: stage k is checked only against the prediction point at t0+k
  int stride_s = 2;                                  // spacing of those points (s)
  double chance_extra_std_m = 0.0;                   // CHANCE mode: std (m) added to the predicted covariance
  int slots() const { return 2 * (window_s / std::max(stride_s, 1)) + 1; }   // points per stage
  int offset(int s) const { return -(window_s / std::max(stride_s, 1)) * stride_s + s * stride_s; }
};

struct Ellipse {
  bool active = false;          // a prediction point exists for this stage/slot
  bool maha_ok = false;         // the inflated covariance is invertible (Mahalanobis rule usable)
  double mean[2] = {0, 0};      // N, E (m)
  double sinv[3] = {0, 0, 0};   // inverse of the 2x2 NE covariance incl. inflation: [a, b, c]
  double cov_pred[3] = {0, 0, 0};   // predicted NE covariance only (no inflation): [nn, ne, ee] (m^2)
  double cov_chance[3] = {0, 0, 0}; // CHANCE mode covariance: cov_pred + chance_extra_std^2 I
  double sigma_max = 0;         // largest std (m), for the log
};

// Avoidance data: ellipse for stage k (0..N) and window slot s, index k * slots + s
struct Avoid {
  int slots = 1;
  int center = 0;                     // slot of the time-aligned point (offset 0)
  std::vector<Ellipse> e;
  const Ellipse& at(int k, int s) const { return e[k * slots + s]; }
};

inline Ellipse makeEllipse(const PredPoint& p, const geo::LocalFrame& fr, const AvoidSettings& s) {
  Ellipse el;
  double n, e, d;
  fr.toNed(p.lat, p.lon, p.alt, n, e, d);
  el.mean[0] = n;
  el.mean[1] = e;
  double S[2][2] = {{0.0, 0.0}, {0.0, 0.0}};
  if (s.use_pred_cov) {                                   // P_ne = J P J' with J = d(N, E) / d(lat, lon, alt)
    const double h = 1e-6;                                // finite-difference step (deg, deg, m)
    double J[2][3];
    const double base[3] = {p.lat, p.lon, p.alt};
    for (int c = 0; c < 3; ++c) {
      double q[3] = {base[0], base[1], base[2]}, r[3] = {base[0], base[1], base[2]};
      q[c] += h; r[c] -= h;
      double n1, e1, d1, n2, e2, d2;
      fr.toNed(q[0], q[1], q[2], n1, e1, d1);
      fr.toNed(r[0], r[1], r[2], n2, e2, d2);
      J[0][c] = (n1 - n2) / (2 * h);
      J[1][c] = (e1 - e2) / (2 * h);
    }
    double JP[2][3];
    for (int i = 0; i < 2; ++i)
      for (int j = 0; j < 3; ++j)
        JP[i][j] = J[i][0] * p.cov[0 * 3 + j] + J[i][1] * p.cov[1 * 3 + j] + J[i][2] * p.cov[2 * 3 + j];
    for (int i = 0; i < 2; ++i)
      for (int j = 0; j < 2; ++j)
        S[i][j] = JP[i][0] * J[j][0] + JP[i][1] * J[j][1] + JP[i][2] * J[j][2];
  }
  el.active = true;                                       // a prediction point exists
  el.cov_pred[0] = S[0][0];
  el.cov_pred[1] = 0.5 * (S[0][1] + S[1][0]);
  el.cov_pred[2] = S[1][1];
  const double xv = s.chance_extra_std_m * s.chance_extra_std_m;
  el.cov_chance[0] = el.cov_pred[0] + xv;
  el.cov_chance[1] = el.cov_pred[1];
  el.cov_chance[2] = el.cov_pred[2] + xv;
  const double min_var = s.inflation_std_m * s.inflation_std_m;
  S[0][0] += min_var; S[1][1] += min_var;
  const double s01 = 0.5 * (S[0][1] + S[1][0]);
  const double det = S[0][0] * S[1][1] - s01 * s01;
  const double tr = S[0][0] + S[1][1];
  el.sigma_max = std::sqrt(std::max(0.5 * tr + std::sqrt(std::max(0.25 * tr * tr - det, 0.0)), 0.0));
  if (!(det > 1e-9)) return el;                           // no inflation and no covariance: no ellipse
  el.sinv[0] = S[1][1] / det;
  el.sinv[1] = -s01 / det;
  el.sinv[2] = S[0][0] / det;
  el.maha_ok = true;
  return el;
}

// pred[i] is at time t_first + i (1 s apart). Stage k (time t0 + k T) gets the points at t0 + k T + offset(s).
inline Avoid buildAvoid(const std::vector<PredPoint>& pred, double t_first, double t0, const geo::LocalFrame& fr,
                        const AvoidSettings& s) {
  Avoid av;
  av.slots = s.slots();
  av.center = av.slots / 2;
  av.e.assign((N + 1) * av.slots, Ellipse{});
  const int H = static_cast<int>(pred.size());
  std::vector<Ellipse> cache(H);                          // each prediction point converted once
  std::vector<bool> done(H, false);
  for (int k = 0; k <= N; ++k) {
    for (int sl = 0; sl < av.slots; ++sl) {
      const long idx = std::lround(t0 + k * T + s.offset(sl) - t_first);
      if (idx < 0 || idx >= H) continue;
      if (!done[idx]) { cache[idx] = makeEllipse(pred[idx], fr, s); done[idx] = true; }
      av.e[k * av.slots + sl] = cache[idx];
    }
  }
  return av;
}

inline double mahalanobis2(const Ellipse& el, double n, double e) {
  const double dn = n - el.mean[0], de = e - el.mean[1];
  return el.sinv[0] * dn * dn + 2.0 * el.sinv[1] * dn * de + el.sinv[2] * de * de;
}

// Standard normal CDF and its inverse (bisection, |error| < 1e-10)
inline double normCdf(double x) { return 0.5 * std::erfc(-x / std::sqrt(2.0)); }
inline double normInv(double p) {
  double lo = -12.0, hi = 12.0;
  for (int i = 0; i < 100; ++i) { const double m = 0.5 * (lo + hi); (normCdf(m) < p ? lo : hi) = m; }
  return 0.5 * (lo + hi);
}

constexpr double kChanceEpsD2 = 1.0;   // m^2: smoothing of d = sqrt(|D|^2 + eps) (gradient defined at d = 0)
constexpr double kChanceEpsQ = 1.0;    // m^4: smoothing of sqrt(D' P D)

// Line-of-sight std (m) of the intruder position towards point (n, e), from covariance cov [nn, ne, ee]
inline double losSigma(const double* cov, const Ellipse& el, double n, double e) {
  const double dn = n - el.mean[0], de = e - el.mean[1];
  const double d = std::sqrt(dn * dn + de * de + kChanceEpsD2);
  const double q = cov[0] * dn * dn + 2.0 * cov[1] * dn * de + cov[2] * de * de;
  return std::sqrt(std::max(q, 0.0) + kChanceEpsQ) / d;
}

// Chance-constraint margin (m): d - r - z * sigma_LOS  (>= 0 required in CHANCE mode)
inline double chanceMargin(const Ellipse& el, double n, double e, double r, double z) {
  const double dn = n - el.mean[0], de = e - el.mean[1];
  const double d = std::sqrt(dn * dn + de * de + kChanceEpsD2);
  return d - r - z * losSigma(el.cov_chance, el, n, e);
}

// Half-space upper bound on P(||X - p|| <= r), X ~ N(mean, cov_pred): Phi(-(d - r) / sigma_LOS). Same metric for
// both risk modes (log), from the predicted covariance only.
inline double collisionProbBound(const Ellipse& el, double n, double e, double r) {
  const double dn = n - el.mean[0], de = e - el.mean[1];
  const double d = std::sqrt(dn * dn + de * de);
  const double sig = losSigma(el.cov_pred, el, n, e);
  if (sig < 1e-6) return d <= r ? 1.0 : 0.0;
  return normCdf(-(d - r) / sig);
}


// NMPC: built once, one solve per control cycle

class Nmpc {
 public:
  static constexpr int P_X0 = 0, P_GOAL = 4, P_UPREV = 8, P_NRM = 10, P_MEAN = 12;
  static constexpr int NV = NU * N + NX * (N + 1);   // controls + states; the slack (soft keep-out) follows at NV
  static constexpr int G_HP = NX * (N + 1);

  struct Solution {
    bool success = false;
    std::string status;
    double solve_ms = 0;
    double max_slack = 0;             // largest slack used (MAHALANOBIS: Mahalanobis^2 units; CHANCE: metres)
    double cost = 0;                  // objective value of the returned solution (incl. the slack penalty)
    std::array<State, N + 1> X{};     // planned states, X[0] = hand-over state
    std::array<Control, N> U{};       // planned controls
  };

  // v_min: stall speed, v_max: cruise speed (m/s); r_dv, r_dphi: weights on the change of v and of the roll command;
  // slots: prediction points per stage (AvoidSettings::slots(), fixed for the life of the solver);
  // soft_w: > 0 = soft keep-out ellipses with linear slack penalty soft_w; 0 = hard (fixed for the life of the solver)
  // chance: risk rule CHANCE instead of MAHALANOBIS, with separation sep_m (m) and z = Phi^-1(1 - eps) (fixed)
  Nmpc(double v_min, double v_max, double r_dv, double r_dphi, int slots, bool jit = false, double soft_w = 0.0,
       bool chance = false, double sep_m = 0.0, double z = 0.0)
      : v_min_(v_min), v_max_(v_max), slots_(std::max(slots, 1)), soft_w_(std::max(soft_w, 0.0)),
        chance_(chance), sep_(std::max(sep_m, 0.0)), z_(z) {
    using casadi::SX;
    using casadi::Slice;
    const int M = (N + 1) * slots_;                       // ellipse constraints (stage x slot)
    m_ = M;
    soft_ = soft_w_ > 0.0;
    nv_ = NV + (soft_ ? M : 0);
    p_sinv_ = P_MEAN + 2 * M;
    np_ = p_sinv_ + 3 * M;
    g_mah_ = G_HP + (N + 1);
    ng_ = g_mah_ + M;
    // const objects: indexing returns SX (indexing a non-const SX returns a proxy type)
    const SX U = SX::sym("U", NU, N), X = SX::sym("X", NX, N + 1), P = SX::sym("P", np_);
    const SX S = SX::sym("S", soft_ ? M : 0);            // keep-out slack (empty when hard)
    auto f = [](const SX& x, const SX& u) {
      return SX::vertcat({u(0) * cos(x(2)), u(0) * sin(x(2)), 9.81 * tan(x(3)) / u(0), u(1) - x(3)});
    };
    const SX goal = P(Slice(P_GOAL, P_GOAL + NX));
    SX obj = 0;
    std::vector<SX> g{X(Slice(), 0) - P(Slice(P_X0, P_X0 + NX))};
    const double q[NX] = {10.0, 10.0, 0.5, 0.0}, r[NU] = {r_dv, r_dphi};
    for (int k = 0; k < N; ++k) {
      const SX xk = X(Slice(), k), uk = U(Slice(), k);
      const SX u_prev = k == 0 ? P(Slice(P_UPREV, P_UPREV + NU)) : U(Slice(), k - 1);
      const SX dx = xk - goal, du = uk - u_prev;
      for (int i = 0; i < NX; ++i) obj += q[i] * dx(i) * dx(i);
      for (int i = 0; i < NU; ++i) obj += r[i] * du(i) * du(i);   // change of control, not its size
      g.push_back(X(Slice(), k + 1) - (xk + T * f(xk, uk)));
    }
    for (int k = 0; k <= N; ++k)                                                     // half-plane
      g.push_back(X(0, k) * P(P_NRM) + X(1, k) * P(P_NRM + 1));
    for (int k = 0; k <= N; ++k) {                                // risk constraint per stage and slot
      for (int sl = 0; sl < slots_; ++sl) {
        const int m = k * slots_ + sl;
        const SX dn = X(0, k) - P(P_MEAN + 2 * m), de = X(1, k) - P(P_MEAN + 2 * m + 1);
        // MAHALANOBIS: a, b, c = inverse inflated covariance; CHANCE: a, b, c = predicted covariance (nn, ne, ee)
        const SX a = P(p_sinv_ + 3 * m), b = P(p_sinv_ + 3 * m + 1), c = P(p_sinv_ + 3 * m + 2);
        const SX quad = a * dn * dn + 2.0 * b * dn * de + c * de * de;
        SX gk;
        if (chance_) {                                            // d - r - z sqrt(D' P D) / d  (m)
          const SX d = sqrt(dn * dn + de * de + kChanceEpsD2);
          gk = d - sep_ - z_ * sqrt(quad + kChanceEpsQ) / d;
        } else {
          gk = quad;                                              // Mahalanobis^2
        }
        g.push_back(soft_ ? SX(gk + S(m)) : gk);
      }
    }
    if (soft_) obj += soft_w_ * sum1(S);                 // linear (exact) penalty, S >= 0 via its bounds
    std::vector<SX> xs{reshape(U, -1, 1), reshape(X, -1, 1)};
    if (soft_) xs.push_back(S);
    casadi::SXDict nlp{{"x", SX::vertcat(xs)}, {"p", P}, {"f", obj}, {"g", SX::vertcat(g)}};
    casadi::Dict opts{{"ipopt.max_iter", 1000}, {"ipopt.max_cpu_time", kMaxSolveS}, {"ipopt.print_level", 0},
                      {"ipopt.sb", "yes"}, {"print_time", false}};
    if (jit) {
      opts["jit"] = true;
      opts["compiler"] = "shell";
      opts["jit_options"] = casadi::Dict{{"flags", std::vector<std::string>{"-O3"}}};
    }
    solver_ = casadi::nlpsol("solver", "ipopt", nlp, opts);

    lbx_.assign(nv_, -casadi::inf);
    ubx_.assign(nv_, casadi::inf);
    for (int m = 0; m < (soft_ ? M : 0); ++m) { lbx_[NV + m] = 0.0; ubx_[NV + m] = 0.0; }   // set per solve
    for (int k = 0; k < N; ++k) {
      lbx_[NU * k] = v_min_;  ubx_[NU * k] = v_max_;
      lbx_[NU * k + 1] = -kPhiMax;  ubx_[NU * k + 1] = kPhiMax;
    }
    for (int k = 0; k <= N; ++k) {
      lbx_[NU * N + NX * k + 3] = -kPhiMax;  ubx_[NU * N + NX * k + 3] = kPhiMax;
    }
  }

  double hp_margin = 0.0;   // m: half-plane tolerance, n'X_k >= -hp_margin (0 = exactly on the line allowed only)
  // soft mode: when a CONVERGED solve still needs slack, also solve from the side-turn guesses and keep the lowest
  // cost (the non-convex risk constraint can leave a straight-through local optimum when the intruder is exactly on
  // the track). Off by default: the previous behaviour.
  bool slack_retry = false;

  double vMin() const { return v_min_; }
  double vMax() const { return v_max_; }
  int slots() const { return slots_; }
  bool soft() const { return soft_; }
  bool chance() const { return chance_; }
  double sepM() const { return sep_; }
  double z() const { return z_; }
  double softWeight() const { return soft_w_; }

  // One solve from the hand-over state x0. u_prev: control in effect now. warm: previous solution (nullptr: cold
  // start), shifted by `shift` steps (time passed since it was computed, in steps of T).
  Solution solve(const State& x0, const State& goal, const Control& u_prev, const std::array<double, 2>& normal,
                 const Avoid& av, const Solution* warm, int shift) {
    std::vector<double> p(np_, 0.0), lbg(ng_, 0.0), ubg(ng_, 0.0), x_init(nv_, 0.0);
    std::vector<double> lbx = lbx_, ubx = ubx_;
    std::vector<bool> used(m_, false);                   // ellipse constraint m active in this solve
    for (int j = 0; j < NX; ++j) { p[P_X0 + j] = x0[j]; p[P_GOAL + j] = goal[j]; }
    p[P_UPREV] = std::min(std::max(u_prev[0], v_min_), v_max_);
    p[P_UPREV + 1] = u_prev[1];
    p[P_NRM] = normal[0];
    p[P_NRM + 1] = normal[1];
    const bool hp_on = std::hypot(normal[0], normal[1]) > 0.0;
    for (int k = 0; k <= N; ++k) {                       // k = 0 is the hand-over state: never constrained
      lbg[G_HP + k] = (hp_on && k > 0) ? -hp_margin : -casadi::inf;
      ubg[G_HP + k] = casadi::inf;
      for (int sl = 0; sl < slots_; ++sl) {
        const int m = k * slots_ + sl;
        const Ellipse& el = av.slots == slots_ ? av.at(k, sl) : Ellipse{};
        const bool use = av.slots == slots_ && k > 0 && el.active && (chance_ || el.maha_ok);
        p[P_MEAN + 2 * m] = el.mean[0];
        p[P_MEAN + 2 * m + 1] = el.mean[1];
        for (int i = 0; i < 3; ++i) p[p_sinv_ + 3 * m + i] = use ? (chance_ ? el.cov_chance[i] : el.sinv[i]) : 0.0;
        lbg[g_mah_ + m] = use ? (chance_ ? 0.0 : kMahalanobisMin) : -casadi::inf;
        ubg[g_mah_ + m] = casadi::inf;
        used[m] = use;
        // slack: MAHALANOBIS 0..5.991 (units of Mahalanobis^2); CHANCE 0..inf (metres); inactive: 0
        if (soft_) ubx[NV + m] = use ? (chance_ ? casadi::inf : kMahalanobisMin) : 0.0;
      }
    }
    // initial guess: previous solution shifted to now, or constant velocity / heading
    if (warm != nullptr && warm->success && shift >= 0 && shift < N) {
      for (int k = 0; k < N; ++k)
        for (int i = 0; i < NU; ++i) x_init[NU * k + i] = warm->U[std::min(k + shift, N - 1)][i];
      for (int k = 0; k <= N; ++k)
        for (int j = 0; j < NX; ++j) x_init[NU * N + NX * k + j] = warm->X[std::min(k + shift, N)][j];
      for (int j = 0; j < NX; ++j) x_init[NU * N + j] = x0[j];
    } else {
      const double v = p[P_UPREV];
      for (int k = 0; k < N; ++k) { x_init[NU * k] = v; x_init[NU * k + 1] = 0.0; }
      for (int k = 0; k <= N; ++k) {
        x_init[NU * N + NX * k + 0] = x0[0] + k * T * v * std::cos(x0[2]);
        x_init[NU * N + NX * k + 1] = x0[1] + k * T * v * std::sin(x0[2]);
        x_init[NU * N + NX * k + 2] = x0[2];
        x_init[NU * N + NX * k + 3] = x0[3];
      }
    }
    // slack guess: just enough to make the initial guess satisfy each active ellipse constraint
    if (soft_) {
      for (int k = 0; k <= N; ++k) {
        const double n = x_init[NU * N + NX * k], e = x_init[NU * N + NX * k + 1];
        for (int sl = 0; sl < slots_; ++sl) {
          const int m = k * slots_ + sl;
          if (!used[m]) { x_init[NV + m] = 0.0; continue; }
          x_init[NV + m] = chance_ ? std::max(-chanceMargin(av.at(k, sl), n, e, sep_, z_), 0.0)
                                   : std::min(std::max(kMahalanobisMin - mahalanobis2(av.at(k, sl), n, e), 0.0),
                                              kMahalanobisMin);
        }
      }
    }

    Solution sol;
    const auto t0 = std::chrono::steady_clock::now();
    casadi::DMDict out = solver_(casadi::DMDict{{"x0", casadi::DM(x_init)}, {"p", casadi::DM(p)},
                                                {"lbx", casadi::DM(lbx)}, {"ubx", casadi::DM(ubx)},
                                                {"lbg", casadi::DM(lbg)}, {"ubg", casadi::DM(ubg)}});
    sol.solve_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    const casadi::Dict st = solver_.stats();
    sol.success = st.at("success").as_bool();
    sol.cost = out.at("f").scalar();
    sol.status = st.count("return_status") ? st.at("return_status").as_string() : "?";
    const std::vector<double> z = out.at("x").get_elements();
    for (int k = 0; k < N; ++k)
      for (int i = 0; i < NU; ++i) sol.U[k][i] = z[NU * k + i];
    for (int k = 0; k <= N; ++k)
      for (int j = 0; j < NX; ++j) sol.X[k][j] = z[NU * N + NX * k + j];
    for (int m = 0; m < (soft_ ? m_ : 0); ++m)
      if (used[m]) sol.max_slack = std::max(sol.max_slack, z[NV + m]);
    return sol;
  }

  // solve(); if Ipopt fails, retry from other initial guesses. "Infeasible_Problem_Detected" is only a LOCAL result
  // (the ellipse constraints are non-convex): from the shifted previous plan Ipopt can get stuck although a plan
  // exists. The guesses are model rollouts from x0 with constant controls: full roll to the allowed side, wings
  // level, slow + full roll, half roll, full roll to the other side. Same NLP - only the starting point changes.
  // side: +1 right / -1 left (sign of Beta). Stops at the first success, after max_retries or budget_ms of solve time.
  Solution solveRobust(const State& x0, const State& goal, const Control& u_prev, const std::array<double, 2>& normal,
                       const Avoid& av, const Solution* warm, int shift, double side, int max_retries,
                       double budget_ms = 600.0, int* retries_used = nullptr) {
    Solution sol = solve(x0, goal, u_prev, normal, av, warm, shift);
    if (retries_used != nullptr) *retries_used = 0;
    const double v0 = std::min(std::max(u_prev[0], v_min_), v_max_), s = side >= 0.0 ? 1.0 : -1.0;
    const double guesses[5][2] = {{v0, s * kPhiMax}, {v0, 0.0}, {v_min_, s * kPhiMax}, {v0, 0.5 * s * kPhiMax},
                                  {v0, -s * kPhiMax}};
    double spent = sol.solve_ms;
    auto guessSolve = [&](int g) {                    // solve from the model rollout of guess g
      Solution w;
      w.success = true;
      w.X[0] = x0;
      const double v = guesses[g][0], pc = guesses[g][1];
      for (int k = 0; k < N; ++k) {
        w.U[k] = {v, pc};
        const State& x = w.X[k];
        w.X[k + 1] = {x[0] + T * v * std::cos(x[2]), x[1] + T * v * std::sin(x[2]),
                      x[2] + T * 9.81 * std::tan(x[3]) / v, x[3] + T * (pc - x[3])};
      }
      const Solution s2 = solve(x0, goal, u_prev, normal, av, &w, 0);
      spent += s2.solve_ms;
      if (retries_used != nullptr) ++*retries_used;
      return s2;
    };
    int g = 0;
    for (; g < 5 && g < max_retries && !sol.success && spent < budget_ms; ++g) {
      const Solution s2 = guessSolve(g);
      if (s2.success) sol = s2;
    }
    if (slack_retry && soft_ && sol.success && sol.max_slack > 1e-6) {   // converged but with slack: other guesses
      for (g = 0; g < 5 && g < max_retries && spent < budget_ms; ++g) {
        const Solution s2 = guessSolve(g);
        if (s2.success && s2.cost < sol.cost) sol = s2;
      }
    }
    sol.solve_ms = spent;
    return sol;
  }

 private:
  double v_min_, v_max_;
  int slots_;
  double soft_w_ = 0.0;
  bool chance_ = false;
  double sep_ = 0.0, z_ = 0.0;                            // CHANCE: separation (m), z = Phi^-1(1 - eps)
  bool soft_ = false;
  int m_ = 0, nv_ = NV;                                   // ellipse constraints; decision variables (+ slack)
  int p_sinv_ = 0, np_ = 0, g_mah_ = 0, ng_ = 0;
  casadi::Function solver_;
  std::vector<double> lbx_, ubx_;
};

}  // namespace nmpc
