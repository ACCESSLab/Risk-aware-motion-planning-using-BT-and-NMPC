
#include <ros/ros.h>
#include <std_msgs/Int16.h>
#include <std_msgs/String.h>
#include <af_to_ros_middleware/AircraftStates.h>
#include <af_to_ros_middleware/ChangeFlightPlan.h>
#include <af_to_ros_middleware/Waypoint.h>
#include <trajectory_prediction/PredictedTrajectory.h>
#include <trajectoryplanner/trajectInitiate.h>
#include <trajectoryplanner/trajectInitiate1.h>
#include <trajectoryplanner/trajectreturn.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nmpc_core.hpp"

namespace {
constexpr double REPLAN_PERIOD_S = 1.0;      // closed-loop period
constexpr double MIN_LEAD_S = 1.0;           // a sent waypoint must be due at least this far ahead (ROS -> AgentFly)
constexpr double V_CRUISE = 55.0;            // m/s: maximum MPC speed = Aircraft_5 cruise speed
constexpr double R_DV = 10.0;                // weight on the change of speed per step
constexpr double R_DPHI = 1.0e5;             // weight on the change of roll command per step
constexpr double GOAL_ARRIVE_M = 50.0;       // sent timed points stop where the plan reaches the return waypoint
constexpr bool USE_DIRECTION_TOPIC = false;  // true: take Beta from /direction instead
constexpr bool USE_JIT = false;              // true: compile the NLP with gcc at start-up
constexpr double GOAL_REACHED_M = 10.0;      // loop ends within this distance of the return waypoint ...
constexpr double GOAL_PASSED_M = 300.0;      // ... or when it is passed (moving away) within this distance
constexpr double STATE_MAX_AGE_S = 2.0;      // intruder state used for the log only if this close in time
constexpr int MAX_CYCLES = 600;              // safety stop
constexpr double ROLL_EST_WINDOW_S = 1.0;    // turn rate for the roll estimate: heading change over this time
constexpr double HEADING_HIST_S = 3.0;       // own heading history kept for it
constexpr double G = 9.81;
constexpr double RETRY_BUDGET_MS = 450.0;    // no further retry once the solves of a cycle took this long

struct PlanConfig {
  const char* mode;          // value of /traject_end needed for this resolution
  const char* aircraft_id;
  double end_lat, end_lon;   // mission destination
  double alt;                // altitude of all waypoints
  double spacing_m;          // spacing of the untimed waypoints (to the return waypoint and along the mission)
  bool notify_tracker;       // publish "new_plan" on /start_track with the first plan
  const char* file;          // last flight plan written to this file ("" = none)
};
const PlanConfig UAV5{"start", "Aircraft_5", 33.8825, -84.4358333, 1220.0, 200.0, true, "Aircraft3.txt"};
const PlanConfig UAV1{"start1", "Aircraft_1", 33.778946, -84.522994, 1097.28, 100.0, false, "Aircraft1.txt"};
const PlanConfig UAV3{"start2", "Aircraft_3", 33.778946, -84.522994, 1097.28, 200.0, false, ""};

struct AcState {               // one aircraft state from /aircraft_states
  bool valid = false;
  double t = 0, lat = 0, lon = 0, alt = 0, heading_deg = 0, v = 0;
  double wall = 0;             // wall-clock time when received (to estimate the simulation time later)
};

double wrapPi(double a) { return std::atan2(std::sin(a), std::cos(a)); }
}  // namespace

class OptimalNode {
 public:
  explicit OptimalNode(ros::NodeHandle& nh) {
    ros::NodeHandle pnh("~");
    double v_stall = 0.0, inflation_ft = 4000.0;
    if (!pnh.getParam("v_stall", v_stall) || !(v_stall > 0.0) || v_stall >= V_CRUISE) {
      ROS_FATAL("Set the stall speed: _v_stall:=<m/s> (0 < v_stall < %.0f)", V_CRUISE);
      ros::shutdown();
      return;
    }
    pnh.param("inflation_ft", inflation_ft, 4000.0);
    pnh.param("compute_delay_s", tau_, 1.0);
    pnh.param("beta", beta_, -1.0);
    pnh.param("fly_failed_solves", fly_failed_, false);
    pnh.param("measured_roll", measured_roll_, true);
    pnh.param("send_stride_s", send_stride_, 3);
    pnh.param("solve_retries", retries_, 5);
    pnh.param("halfplane_tol_m", hp_tol_, 1.0);
    std::string timed;
    pnh.param<std::string>("timed_points", timed, "all");
    timed_first_only_ = timed == "first";
    timed_none_ = timed == "none";
    pnh.param("time_slack_s", time_slack_, 0.0);
    pnh.param("soft_w", soft_w_, 0.0);
    soft_w_ = std::max(soft_w_, 0.0);
    std::string risk_mode;
    pnh.param<std::string>("risk_mode", risk_mode, "mahalanobis");
    chance_ = risk_mode == "chance";
    if (!chance_ && risk_mode != "mahalanobis")
      ROS_WARN("Unknown ~risk_mode \"%s\": using mahalanobis", risk_mode.c_str());
    double sep_ft = 2000.0;
    pnh.param("sep_ft", sep_ft, 2000.0);
    pnh.param("risk_eps", risk_eps_, 0.05);
    risk_eps_ = std::min(std::max(risk_eps_, 1e-6), 0.5);
    sep_m_ = std::max(sep_ft, 0.0) * 0.3048;
    risk_z_ = nmpc::normInv(1.0 - risk_eps_);
    pnh.param("chance_extra_std_m", avoid_.chance_extra_std_m, 0.0);
    pnh.param("slack_retry", slack_retry_, false);
    avoid_.chance_extra_std_m = std::max(avoid_.chance_extra_std_m, 0.0);
    retries_ = std::max(retries_, 0);
    hp_tol_ = std::max(hp_tol_, 0.0);
    send_stride_ = std::min(std::max(send_stride_, 1), nmpc::N);
    pnh.param("send_first_s", send_first_k_, send_stride_);
    send_first_k_ = std::min(std::max(send_first_k_, 1), nmpc::N);
    pnh.param("time_window_s", avoid_.window_s, 0);
    pnh.param("time_window_stride_s", avoid_.stride_s, 2);
    avoid_.window_s = std::max(avoid_.window_s, 0);
    avoid_.stride_s = std::max(avoid_.stride_s, 1);
    pnh.param("use_pred_cov", avoid_.use_pred_cov, true);
    pnh.param<std::string>("debug_csv", debug_csv_, "");
    pnh.param<std::string>("run_tag", run_tag_, "");
    inflation_ft_ = inflation_ft;
    avoid_.inflation_std_m = inflation_ft * 0.3048 / 3.0;
    mpc_ = std::make_unique<nmpc::Nmpc>(v_stall, V_CRUISE, R_DV, R_DPHI, avoid_.slots(), USE_JIT, soft_w_, chance_, sep_m_, risk_z_);
    mpc_->hp_margin = hp_tol_;
    mpc_->slack_retry = slack_retry_;
    ROS_INFO("Closed-loop NMPC: every %.1f s, computation delay %.1f s, speed %.1f .. %.1f m/s, R = diag(%.0f, %.0f)",
             REPLAN_PERIOD_S, tau_, v_stall, V_CRUISE, R_DV, R_DPHI);
    ROS_INFO("Horizon %d s, half-plane beta %.0f (%s), prediction window +-%d s every %d s (%d points per stage), "
             "failed solves %s", nmpc::N, beta_, beta_ < 0 ? "left" : (beta_ > 0 ? "right" : "none"),
             avoid_.window_s, avoid_.stride_s, avoid_.slots(), fly_failed_ ? "flown (W2)" : "not sent");
    ROS_INFO("Initial roll: %s; sent waypoints: first at t0 + %d s, then every %d s (%s timed)",
             measured_roll_ ? "estimated from the measured turn rate (1 s)" : "taken from the previous plan",
             send_first_k_, send_stride_, timed_none_ ? "none" : (timed_first_only_ ? "only the first" : "all"));
    ROS_INFO("Failed solves: up to %d retries from other initial guesses; half-plane tolerance %.2f m", retries_,
             hp_tol_);
    if (chance_)
      ROS_INFO("Risk rule: CHANCE CONSTRAINT P(intruder within %.0f m) <= %.3f per step (z = %.3f), predicted covariance "
               "+ %.0f m std; %s", sep_m_, risk_eps_, risk_z_, avoid_.chance_extra_std_m,
               soft_w_ > 0.0 ? "SOFT (slack in metres)" : "hard");
    else
      ROS_INFO("Risk rule: MAHALANOBIS keep-out ellipse (95%%), %s", soft_w_ > 0.0 ? "SOFT" : "hard");
    if (soft_w_ > 0.0)
      ROS_INFO("Slack: linear penalty %.3g (half-plane stays hard); retry from side guesses when slack is used: %s",
               soft_w_, slack_retry_ ? "on" : "off");
    ROS_INFO("Comparison metrics (log): separation %.0f m, eps %.3f", sep_m_, risk_eps_);
    ROS_INFO("Ellipse: %s + %.0f ft inflation (std %.0f m)%s%s",
             avoid_.use_pred_cov ? "predicted covariance (MC dropout)" : "deterministic prediction", inflation_ft,
             avoid_.inflation_std_m, debug_csv_.empty() ? "" : ", log: ", debug_csv_.c_str());

    pub_plan_ = nh.advertise<af_to_ros_middleware::ChangeFlightPlan>("/change_fp", 1);
    pub_tracker_ = nh.advertise<std_msgs::String>("/start_track", 1);
    subs_.push_back(nh.subscribe("/start_traject", 1, &OptimalNode::startUav5, this));
    subs_.push_back(nh.subscribe("/start_traject3", 1, &OptimalNode::startUav1, this));
    subs_.push_back(nh.subscribe("/start_traject2", 1, &OptimalNode::startUav3, this));
    subs_.push_back(nh.subscribe("/return_traject", 1, &OptimalNode::returnCallback, this));
    subs_.push_back(nh.subscribe("prediction", 1, &OptimalNode::predictionCallback, this));
    subs_.push_back(nh.subscribe("direction", 1, &OptimalNode::directionCallback, this));
    subs_.push_back(nh.subscribe("traject_end", 1, &OptimalNode::trajectEndCallback, this));
    subs_.push_back(nh.subscribe("/aircraft_states", 10, &OptimalNode::statesCallback, this));
    timer_ = nh.createTimer(ros::Duration(REPLAN_PERIOD_S), &OptimalNode::cycle, this);
  }

 private:

  // inputs
  void trajectEndCallback(const std_msgs::String::ConstPtr& msg) {
    std::lock_guard<std::mutex> l(in_mtx_);
    start_nmpc_ = msg->data;
    ROS_INFO("The start value is %s", start_nmpc_.c_str());
  }
  void directionCallback(const std_msgs::Int16::ConstPtr& msg) {
    std::lock_guard<std::mutex> l(in_mtx_);
    beta_topic_ = msg->data;
  }
  void returnCallback(const trajectoryplanner::trajectreturn::ConstPtr& msg) {
    std::lock_guard<std::mutex> l(in_mtx_);
    north_ = msg->pn;
    east_ = msg->pe;
    ROS_INFO("Return waypoint NED: north %.1f, east %.1f", north_, east_);
  }
  void startUav5(const trajectoryplanner::trajectInitiate::ConstPtr& m) { request(&UAV5, m->lt, m->ln); }
  void startUav1(const trajectoryplanner::trajectInitiate::ConstPtr& m) { request(&UAV1, m->lt, m->ln); }
  void startUav3(const trajectoryplanner::trajectInitiate1::ConstPtr& m) { request(&UAV3, m->lt, m->ln); }
  void request(const PlanConfig* cfg, double lat, double lon) {
    std::lock_guard<std::mutex> l(in_mtx_);
    pending_ = cfg;
    pending_lat_ = lat;
    pending_lon_ = lon;
    ROS_INFO("%s: start waypoint %.6f, %.6f - waiting for the return waypoint and /traject_end", cfg->aircraft_id, lat,
             lon);
  }
  void predictionCallback(const trajectory_prediction::PredictedTrajectory::ConstPtr& msg) {
    std::vector<nmpc::PredPoint> pred;
    pred.reserve(msg->trajectory.size());
    for (const auto& s : msg->trajectory) {
      nmpc::PredPoint p{s.mean.x, s.mean.y, s.mean.z, {}};
      for (size_t i = 0; i < 9 && i < s.covariance.size(); ++i) p.cov[i] = s.covariance[i];
      pred.push_back(p);
    }
    std::lock_guard<std::mutex> l(pred_mtx_);
    pred_.swap(pred);
    pred_t_first_ = msg->header.stamp.toSec();       // time of the first point (PIT_node.py)
  }
  void statesCallback(const af_to_ros_middleware::AircraftStates::ConstPtr& msg) {
    std::lock_guard<std::mutex> l(state_mtx_);
    for (const auto& s : msg->states) {
      AcState* dst = s.id == "Aircraft_4" ? &intruder_ : (s.id == own_id_ ? &own_ : nullptr);
      if (dst == nullptr) continue;
      dst->valid = true;
      dst->t = s.time.toSec();
      dst->lat = s.lat;
      dst->lon = s.lon;
      dst->alt = s.alt;
      dst->heading_deg = s.heading;
      dst->v = s.horiz_speed;
      dst->wall = ros::WallTime::now().toSec();
      if (dst == &own_ && (own_hist_.empty() || dst->t > own_hist_.back()[0])) {   // heading history (roll estimate)
        own_hist_.push_back({dst->t, dst->heading_deg});
        while (own_hist_.size() > 2 && own_hist_.front()[0] < dst->t - HEADING_HIST_S) own_hist_.pop_front();
      }
    }
  }

  // Roll from the measured turn rate: phi = atan(v * dpsi/dt / g) over the last ROLL_EST_WINDOW_S (right turn > 0,
  // as in the model psi_dot = g tan(phi) / v). Clipped to the model's roll limit. Returns false without enough history.
  static bool rollFromTurnRate(const std::deque<std::array<double, 2>>& hist, double t, double v, double& roll) {
    if (hist.size() < 2) return false;
    const std::array<double, 2>* old = nullptr;          // latest sample at least ROLL_EST_WINDOW_S before t
    for (auto it = hist.rbegin(); it != hist.rend(); ++it)
      if ((*it)[0] <= t - ROLL_EST_WINDOW_S + 1e-3) { old = &*it; break; }
    if (old == nullptr) return false;
    const auto& now = hist.back();
    const double dt = now[0] - (*old)[0];
    if (dt <= 0.0) return false;
    const double rate = wrapPi((now[1] - (*old)[1]) * M_PI / 180.0) / dt;
    roll = std::atan(std::max(v, 1.0) * rate / G);
    roll = std::min(std::max(roll, -nmpc::kPhiMax), nmpc::kPhiMax);
    return true;
  }


  // control loop
  void cycle(const ros::TimerEvent&) {
    std::unique_lock<std::mutex> busy(cycle_mtx_, std::try_to_lock);
    if (!busy.owns_lock()) return;                     // previous cycle still running
    if (!active_ && !tryStart()) return;

    AcState own, intr;
    std::deque<std::array<double, 2>> hist;
    {
      std::lock_guard<std::mutex> l(state_mtx_);
      own = own_;
      intr = intruder_;
      hist = own_hist_;
    }
    if (!own.valid) {
      ROS_WARN_THROTTLE(5, "%s: no state on /aircraft_states yet", cfg_->aircraft_id);
      return;
    }
    if (own.t <= last_state_t_) return;                // no new state since the last cycle
    last_state_t_ = own.t;

    // measured state in the conflict frame (origin = start waypoint)
    double n, e, d;
    frame_.toNed(own.lat, own.lon, own.alt, n, e, d);
    const double psi = goal_[2] + wrapPi(own.heading_deg * M_PI / 180.0 - goal_[2]);   // unwrapped near the course
    double roll_plan = 0.0, roll_cmd = 0.0;
    if (have_sol_) {                                    // roll and roll command of the plan in effect
      const int k_now = static_cast<int>(std::lround((own.t - sol_t_) / nmpc::T));
      roll_plan = sol_.X[std::min(std::max(k_now, 0), nmpc::N)][3];
      roll_cmd = sol_.U[std::min(std::max(k_now, 0), nmpc::N - 1)][1];
    }
    double roll_meas = std::nan("");
    const bool have_meas = rollFromTurnRate(hist, own.t, own.v, roll_meas);
    // roll in x0: measured (turn rate) by default; the previous plan's value if off or not enough history yet
    const double roll = (measured_roll_ && have_meas) ? roll_meas : roll_plan;
    roll_meas_ = roll_meas;
    roll_plan_ = roll_plan;
    const nmpc::State x0{n, e, psi, roll};             // measured state at own.t
    // hand-over state at t0 = t + tau: the aircraft keeps flying its current plan meanwhile (speed and roll command
    // in effect; before the first plan: straight along the mission)
    const double t0 = own.t + tau_;
    const double v_now = std::max(own.v, 1.0);
    const double roll_h = std::min(std::max(x0[3] + tau_ * (roll_cmd - x0[3]), -nmpc::kPhiMax), nmpc::kPhiMax);
    const nmpc::State xh{x0[0] + tau_ * v_now * std::cos(x0[2]), x0[1] + tau_ * v_now * std::sin(x0[2]),
                         x0[2] + tau_ * G * std::tan(x0[3]) / v_now, roll_h};
    const int shift = have_sol_ ? static_cast<int>(std::lround((t0 - sol_t_) / nmpc::T)) : 0;

    // end of the avoidance: return waypoint reached or passed
    const double dist_goal = std::hypot(goal_[0] - n, goal_[1] - e);
    const bool moving_away = (goal_[0] - n) * std::cos(psi) + (goal_[1] - e) * std::sin(psi) < 0;
    if (dist_goal < GOAL_REACHED_M || (dist_goal < GOAL_PASSED_M && moving_away) || cycles_ >= MAX_CYCLES) {
      ROS_INFO("%s: avoidance finished after %d cycles (%.0f m from the return waypoint); the last plan continues "
               "the mission", cfg_->aircraft_id, cycles_, dist_goal);
      finish();
      return;
    }

    // latest prediction, time-aligned with the plan (step k at t0 + k)
    nmpc::Avoid av;
    bool have_pred;
    {
      std::lock_guard<std::mutex> l(pred_mtx_);
      have_pred = !pred_.empty();
      av = nmpc::buildAvoid(pred_, pred_t_first_, t0, frame_, avoid_);
    }
    if (!have_pred) ROS_WARN_THROTTLE(5, "No prediction received: planning without the avoidance constraints");

    // failed solve: retried from other initial guesses (Ipopt's "infeasible" is only local), same problem
    const nmpc::Nmpc::Solution sol = mpc_->solveRobust(xh, goal_, {own.v, roll_cmd}, normal_, av,
                                                       have_sol_ ? &sol_ : nullptr, shift, beta_used_, retries_,
                                                       RETRY_BUDGET_MS, &retries_used_);
    ++cycles_;
    // failed solve (W2): fly the returned controls through the model -> always a flyable path
    nmpc::Nmpc::Solution plan = sol;
    const bool fallback = !sol.success && fly_failed_ && flyControls(xh, sol, plan);
    SendInfo info;
    if (sol.success || fallback) {                      // otherwise nothing sent, the previous plan stays active
      info = publishPlan(plan, t0, own, x0);
      info.fallback = fallback;
      if (info.sent) {
        sol_ = plan;
        sol_.success = true;                            // usable as warm start
        sol_t_ = t0;
        have_sol_ = true;
      }
    }
    logCycle(own, intr, x0, av, plan, dist_goal, info, t0);
  }

  bool tryStart() {
    std::lock_guard<std::mutex> l(in_mtx_);
    if (pending_ == nullptr) return false;
    const PlanConfig& c = *pending_;
    const std::string mode = c.mode;
    const bool ready = mode == "start"  ? (north_ != 0 && !start_nmpc_.empty())
                     : mode == "start1" ? (north_ != 0 && east_ != 0 && !start_nmpc_.empty())
                                        : (north_ != 0 || east_ != 0);
    if (!ready) return false;
    if (start_nmpc_ != mode) {
      ROS_WARN("/traject_end is \"%s\", %s needs \"%s\": no avoidance", start_nmpc_.c_str(), c.aircraft_id, c.mode);
      pending_ = nullptr;
      north_ = east_ = 0;
      start_nmpc_.clear();
      return false;
    }
    cfg_ = pending_;
    pending_ = nullptr;
    frame_ = nmpc::geo::LocalFrame(pending_lat_, pending_lon_, cfg_->alt);    // NED origin = start waypoint
    double n_end, e_end, d_end;
    frame_.toNed(cfg_->end_lat, cfg_->end_lon, cfg_->alt, n_end, e_end, d_end);
    const double course = std::atan2(e_end, n_end);                          // route course to the destination
    goal_ = {north_, east_, course, 0.0};
    const double beta = USE_DIRECTION_TOPIC ? double(beta_topic_) : beta_;
    beta_used_ = beta;
    const double nx = -beta * east_, ny = beta * north_, nn = std::hypot(nx, ny);
    normal_ = nn > 1e-6 ? std::array<double, 2>{nx / nn, ny / nn} : std::array<double, 2>{0.0, 0.0};
    {
      std::lock_guard<std::mutex> s(state_mtx_);
      own_id_ = cfg_->aircraft_id;
      own_ = AcState{};
    }
    active_ = true;
    have_sol_ = false;
    first_plan_ = true;
    cycles_ = 0;
    last_state_t_ = 0;
    openLog();
    ROS_INFO("%s: closed-loop avoidance started, return waypoint N %.0f E %.0f, route course %.1f deg",
             cfg_->aircraft_id, north_, east_, std::fmod(course * 180.0 / M_PI + 360.0, 360.0));
    return true;
  }

  void finish() {
    active_ = false;
    have_sol_ = false;
    if (log_.is_open()) log_.close();
    if (plan_log_.is_open()) plan_log_.close();
    std::lock_guard<std::mutex> l(in_mtx_);                // reset for the next conflict
    north_ = east_ = 0;
    start_nmpc_.clear();
    beta_topic_ = 0;
  }


  // output
  // W2: simulate the solver's (possibly unconverged) controls from the hand-over state with the MPC model
  bool flyControls(const nmpc::State& xh, const nmpc::Nmpc::Solution& in, nmpc::Nmpc::Solution& out) const {
    out = in;
    out.X[0] = xh;
    for (int k = 0; k < nmpc::N; ++k) {
      double v = in.U[k][0], pc = in.U[k][1];
      if (!std::isfinite(v) || !std::isfinite(pc)) return false;
      v = std::min(std::max(v, mpc_->vMin()), mpc_->vMax());
      pc = std::min(std::max(pc, -nmpc::kPhiMax), nmpc::kPhiMax);
      out.U[k] = {v, pc};
      const nmpc::State& x = out.X[k];
      nmpc::State nx{x[0] + nmpc::T * v * std::cos(x[2]), x[1] + nmpc::T * v * std::sin(x[2]),
                     x[2] + nmpc::T * 9.81 * std::tan(x[3]) / v, x[3] + nmpc::T * (pc - x[3])};
      nx[3] = std::min(std::max(nx[3], -nmpc::kPhiMax), nmpc::kPhiMax);
      out.X[k + 1] = nx;
    }
    return true;
  }

  struct SendInfo {
    bool sent = false;
    bool fallback = false;           // W2: a failed solve's controls were flown and sent
    double delay_s = std::nan("");   // estimated simulation time from the measured state to sending
    int dropped = 0;                 // leading waypoints dropped (due too soon or behind the aircraft)
    int k_first_sent = 1;            // stage of the first sent waypoint (log)
  };

  SendInfo publishPlan(const nmpc::Nmpc::Solution& sol, double t0, const AcState& own, const nmpc::State& x0) {
    SendInfo info;
    // estimated simulation time now and where the aircraft is now (straight on from the measured state)
    info.delay_s = ros::WallTime::now().toSec() - own.wall;
    const double t_now = own.t + info.delay_s;
    const double pn = x0[0] + info.delay_s * own.v * std::cos(x0[2]);
    const double pe = x0[1] + info.delay_s * own.v * std::sin(x0[2]);
    const double hn = std::cos(x0[2]), he = std::sin(x0[2]);
    int k_first = 1;
    while (k_first <= nmpc::N &&
           (t0 + k_first * nmpc::T < t_now + MIN_LEAD_S ||
            (sol.X[k_first][0] - pn) * hn + (sol.X[k_first][1] - pe) * he <= 0.0)) {
      ++k_first;
    }
    info.dropped = k_first - 1;
    if (k_first > nmpc::N) {
      ROS_WARN("%s: every planned point is due too soon or behind the aircraft (delay %.2f s) - plan not sent",
               cfg_->aircraft_id, info.delay_s);
      return info;
    }
    af_to_ros_middleware::ChangeFlightPlan plan;
    plan.id = cfg_->aircraft_id;
    int idx = 1;
    auto add = [&](double lat, double lon, bool timed, double t) {
      af_to_ros_middleware::Waypoint wp;
      wp.name = "Interim_" + std::to_string(idx++);     // "Interim_": the middleware's waypoint callback skips it
      wp.lat = lat;
      wp.lon = lon;
      wp.alt = cfg_->alt;
      wp.hasRelativeTime = timed;
      wp.relativeTime = ros::Time(timed ? t : 0.0);    // absolute simulation time
      plan.waypoints.push_back(wp);
    };
    auto lla = [&](double n, double e, double& lat, double& lon) {
      double h;
      frame_.toGeodetic(n, e, 0.0, lat, lon, h);
    };
    // 1) planned states, timed - only up to where the plan reaches the return waypoint (the stages after that would
    //    circle it: the aircraft cannot stop there). Every send_stride_s-th stage (k = 3, 6, ..., 15 by default) so the
    //    first waypoint AgentFly flies to lies far enough ahead to carry the planned turn; plus k_last if not on it.
    int k_last = nmpc::N;
    for (int k = k_first; k <= nmpc::N; ++k) {
      if (std::hypot(goal_[0] - sol.X[k][0], goal_[1] - sol.X[k][1]) <= GOAL_ARRIVE_M) { k_last = k; break; }
    }
    double lat = 0, lon = 0;
    bool first = true;
    for (int k = k_first; k <= k_last; ++k) {
      if (k != k_last && (k < send_first_k_ || (k - send_first_k_) % send_stride_ != 0)) continue;
      if (first) { info.k_first_sent = k; first = false; }
      lla(sol.X[k][0], sol.X[k][1], lat, lon);
      add(lat, lon, !timed_none_ && (!timed_first_only_ || k == info.k_first_sent), t0 + k * nmpc::T + time_slack_);
    }
    // 2) straight to the return waypoint, untimed, return waypoint included (skipped if the plan already reached it)
    const double n0 = sol.X[k_last][0], e0 = sol.X[k_last][1];
    const double dist = std::hypot(goal_[0] - n0, goal_[1] - e0);
    if (dist > GOAL_ARRIVE_M) {
      const int n_ret = std::max(1, static_cast<int>(std::ceil(dist / cfg_->spacing_m)));
      for (int i = 1; i <= n_ret; ++i) {
        lla(n0 + (goal_[0] - n0) * i / n_ret, e0 + (goal_[1] - e0) * i / n_ret, lat, lon);
        add(lat, lon, false, 0.0);
      }
    }
    // 3) mission from the return waypoint to the destination, untimed (as in the Python: points 1 .. n-1)
    double lat_r, lon_r;
    lla(goal_[0], goal_[1], lat_r, lon_r);
    const int n_mis = static_cast<int>(nmpc::geo::haversine(lat_r, lon_r, cfg_->alt, cfg_->end_lat, cfg_->end_lon,
                                                            cfg_->alt) / cfg_->spacing_m);
    for (int i = 1; i < n_mis; ++i)
      add(lat_r + i * (cfg_->end_lat - lat_r) / n_mis, lon_r + i * (cfg_->end_lon - lon_r) / n_mis, false, 0.0);

    if (first_plan_ && cfg_->notify_tracker) {
      std_msgs::String s;
      s.data = "new_plan";
      pub_tracker_.publish(s);
    }
    first_plan_ = false;
    pub_plan_.publish(plan);
    if (cfg_->file[0] != '\0') {
      std::ofstream f(cfg_->file);
      f << plan;
    }
    info.sent = true;
    return info;
  }

  void openLog() {
    if (debug_csv_.empty()) return;
    std::string path = debug_csv_;
    if (path.size() > 4 && path.compare(path.size() - 4, 4, ".csv") == 0) path.resize(path.size() - 4);
    if (!run_tag_.empty()) path += "_" + run_tag_;
    const std::string suffix = std::string("_") + cfg_->aircraft_id + "_" + std::to_string(++log_count_) + ".csv";
    plan_log_.open(path + "_plan" + suffix);
    if (plan_log_)
      plan_log_ << "run_tag,cycle,t_state,t_plan,k,t,status,success,sent,fallback,max_slack,n,e,lat,lon,alt,"
                   "psi_deg,phi_deg,v_cmd,phi_cmd_deg,pred_n,pred_e,pred_sigma_max_m\n";
    path += suffix;
    log_.open(path);
    if (!log_) {
      ROS_WARN("Cannot write the MPC log %s", path.c_str());
      return;
    }
    log_ << "t,cycle,status,solve_ms,sent,own_n,own_e,own_alt,own_heading_deg,own_v,cmd_v,cmd_roll_deg,"
            "plan_n_first,plan_e_first,dist_return_m,intr_n,intr_e,intr_alt,sep_h_m,sep_v_m,"
            "pred_n_k1,pred_e_k1,pred_sigma_k1_m,min_maha2_plan,active_stages,tau_s,send_delay_s,dropped,fallback,"
            "roll_meas_deg,roll_plan_deg,roll_used_deg,retries,max_slack,risk_mode,pcoll_max,chance_margin_min_m,"
            "run_tag,use_pred_cov,inflation_ft,soft_w,sep_ft,risk_eps,slack_retry\n";
    ROS_INFO("MPC log: %s", path.c_str());
  }

  void logCycle(const AcState& own, const AcState& intr, const nmpc::State& x0, const nmpc::Avoid& av,
                const nmpc::Nmpc::Solution& sol, double dist_goal, const SendInfo& info, double t0) {
    const double nan = std::nan("");
    double in = nan, ie = nan, id = nan, sep_h = nan, sep_v = nan, intr_alt = nan;
    if (intr.valid && std::fabs(intr.t - own.t) < STATE_MAX_AGE_S) {          // actual intruder (truth)
      frame_.toNed(intr.lat, intr.lon, intr.alt, in, ie, id);
      sep_h = std::hypot(in - x0[0], ie - x0[1]);
      sep_v = std::fabs(intr.alt - own.alt);
      intr_alt = intr.alt;
    }
    double min_m2 = nan;                                // closest the plan comes to an ellipse (>= 5.991 required)
    double pcoll_max = nan, cmargin_min = nan;          // common comparison metrics (both risk modes)
    int n_active = 0;
    for (int k = 1; k <= nmpc::N; ++k) {
      for (int sl = 0; sl < av.slots; ++sl) {
        const nmpc::Ellipse& el = av.at(k, sl);
        if (!el.active) continue;
        ++n_active;
        if (el.maha_ok) {
          const double m2 = nmpc::mahalanobis2(el, sol.X[k][0], sol.X[k][1]);
          if (std::isnan(min_m2) || m2 < min_m2) min_m2 = m2;
        }
        const double pc = nmpc::collisionProbBound(el, sol.X[k][0], sol.X[k][1], sep_m_);
        if (std::isnan(pcoll_max) || pc > pcoll_max) pcoll_max = pc;
        const double cm = nmpc::chanceMargin(el, sol.X[k][0], sol.X[k][1], sep_m_, risk_z_);
        if (std::isnan(cmargin_min) || cm < cmargin_min) cmargin_min = cm;
      }
    }
    const nmpc::Ellipse& e1 = av.at(1, av.center);              // time-aligned point at +1 s (log)
    std::string what;
    if (info.sent && info.fallback) what = sol.status + " -> controls flown (W2)";
    else if (info.sent && sol.max_slack > 1e-6) {
      char buf[64];
      std::snprintf(buf, sizeof(buf), "plan sent (soft, max slack %.2f%s)", sol.max_slack, chance_ ? " m" : "");
      what = buf;
    }
    else if (info.sent) what = "plan sent";
    else what = sol.success ? "not sent" : sol.status;
    ROS_INFO("%s t %.1f | %s %.0f ms (delay %.2f s, %d dropped) | %.0f m to return wp | separation %.0f m h, %.0f m v "
             "| min Mahalanobis² %.1f, max P(coll) %.3f (%d ellipses)", cfg_->aircraft_id, own.t, what.c_str(),
             sol.solve_ms, info.delay_s, info.dropped, dist_goal, sep_h, sep_v, min_m2, pcoll_max, n_active);
    if (!log_.is_open()) return;
    log_.precision(10);
    const int kf = std::min(std::max(info.k_first_sent, 1), nmpc::N);   // first sent planned point
    log_ << own.t << ',' << cycles_ << ',' << sol.status << ',' << sol.solve_ms << ',' << info.sent << ','
         << x0[0] << ',' << x0[1] << ',' << own.alt << ',' << own.heading_deg << ',' << own.v << ','
         << sol.U[0][0] << ',' << sol.U[0][1] * 180.0 / M_PI << ',' << sol.X[kf][0] << ',' << sol.X[kf][1] << ','
         << dist_goal << ',' << in << ',' << ie << ',' << intr_alt << ',' << sep_h << ',' << sep_v << ','
         << (e1.active ? e1.mean[0] : nan) << ',' << (e1.active ? e1.mean[1] : nan) << ','
         << (e1.active ? e1.sigma_max : nan) << ',' << min_m2 << ',' << n_active << ',' << tau_ << ','
         << info.delay_s << ',' << info.dropped << ',' << info.fallback << ',' << roll_meas_ * 180.0 / M_PI << ','
         << roll_plan_ * 180.0 / M_PI << ',' << x0[3] * 180.0 / M_PI << ',' << retries_used_ << ','
         << sol.max_slack << ',' << (chance_ ? "chance" : "mahalanobis") << ',' << pcoll_max << ','
         << cmargin_min << ',' << run_tag_ << ',' << avoid_.use_pred_cov << ',' << inflation_ft_ << ',' << soft_w_
         << ',' << sep_m_ / 0.3048 << ',' << risk_eps_ << ',' << slack_retry_ << '\n';
    log_.flush();
    logPlan(own.t, t0, av, sol, info);
  }

  // whole planned horizon of this cycle (k = 0 is the hand-over state at t0), also for failed / unsent solves
  void logPlan(double t_state, double t0, const nmpc::Avoid& av, const nmpc::Nmpc::Solution& sol,
               const SendInfo& info) {
    if (!plan_log_.is_open()) return;
    const double nan = std::nan("");
    plan_log_.precision(12);
    for (int k = 0; k <= nmpc::N; ++k) {
      double lat, lon, alt;
      frame_.toGeodetic(sol.X[k][0], sol.X[k][1], 0.0, lat, lon, alt);
      const nmpc::Ellipse& el = av.at(k, av.center);
      const bool u = k < nmpc::N;
      plan_log_ << run_tag_ << ',' << cycles_ << ',' << t_state << ',' << t0 << ',' << k << ',' << t0 + k * nmpc::T
                << ',' << sol.status << ',' << sol.success << ',' << info.sent << ',' << info.fallback << ','
                << sol.max_slack << ',' << sol.X[k][0] << ',' << sol.X[k][1] << ',' << lat << ',' << lon << ','
                << alt << ',' << sol.X[k][2] * 180.0 / M_PI << ',' << sol.X[k][3] * 180.0 / M_PI << ','
                << (u ? sol.U[k][0] : nan) << ',' << (u ? sol.U[k][1] * 180.0 / M_PI : nan) << ','
                << (el.active ? el.mean[0] : nan) << ',' << (el.active ? el.mean[1] : nan) << ','
                << (el.active ? el.sigma_max : nan) << '\n';
    }
    plan_log_.flush();
  }

  std::unique_ptr<nmpc::Nmpc> mpc_;
  nmpc::AvoidSettings avoid_;
  ros::Publisher pub_plan_, pub_tracker_;
  std::vector<ros::Subscriber> subs_;
  ros::Timer timer_;

  std::mutex in_mtx_, pred_mtx_, state_mtx_, cycle_mtx_;
  // conflict inputs
  double north_ = 0, east_ = 0;
  std::string start_nmpc_;
  int beta_topic_ = 0;
  const PlanConfig* pending_ = nullptr;
  double pending_lat_ = 0, pending_lon_ = 0;
  // prediction and states
  std::vector<nmpc::PredPoint> pred_;
  double pred_t_first_ = 0;
  std::string own_id_ = "Aircraft_5";
  AcState own_, intruder_;
  // loop state
  bool active_ = false, have_sol_ = false, first_plan_ = true;
  const PlanConfig* cfg_ = nullptr;
  nmpc::geo::LocalFrame frame_;
  nmpc::State goal_{};
  std::array<double, 2> normal_{};
  nmpc::Nmpc::Solution sol_;
  double sol_t_ = 0, last_state_t_ = 0;
  int cycles_ = 0;
  // log
  double tau_ = 1.0;                 // computation delay (s): hand-over time
  double beta_ = -1.0;               // half-plane side
  bool fly_failed_ = false;          // W2 (off by default)
  bool measured_roll_ = true;        // roll in x0 from the measured turn rate
  int send_stride_ = 3;              // send every n-th planned state (s apart)
  int send_first_k_ = 3;             // first sent planned state (t0 + this); further ahead = larger offset sooner
  bool timed_first_only_ = false;    // true: only the first sent waypoint is timed (as the Aircraft_4 replay)
  bool timed_none_ = false;          // true: no waypoint is timed (AgentFly flies the path at its cruise speed)
  double time_slack_ = 0.0;          // s added to the waypoint times (> 0: AgentFly never has to speed up to be on time)
  int retries_ = 5, retries_used_ = 0;   // extra solves from other initial guesses after a failed solve
  double hp_tol_ = 1.0;              // m: half-plane tolerance (the route lies ON the half-plane line)
  double soft_w_ = 0.0;              // > 0: soft keep-out ellipses, linear slack penalty (0 = hard)
  bool chance_ = false;              // risk rule: false = Mahalanobis ellipse (default), true = chance constraint
  bool slack_retry_ = false;         // soft: also try the side guesses when a converged plan uses slack
  double sep_m_ = 609.6, risk_eps_ = 0.05, risk_z_ = 1.645;   // separation (m), eps per step, z = Phi^-1(1 - eps)
  double beta_used_ = -1.0;          // side of this resolution (first retry guess turns to it)
  std::deque<std::array<double, 2>> own_hist_;   // own (t, heading_deg), last HEADING_HIST_S
  double roll_meas_ = 0, roll_plan_ = 0;         // for the log (rad)
  std::string debug_csv_, run_tag_;
  double inflation_ft_ = 4000.0;
  std::ofstream log_, plan_log_;
  int log_count_ = 0;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "optimal_node_pub");
  ros::NodeHandle nh;
  OptimalNode node(nh);
  ros::AsyncSpinner spinner(4);   // the control loop runs in the timer; states and predictions keep coming
  spinner.start();
  ros::waitForShutdown();
  return 0;
}
