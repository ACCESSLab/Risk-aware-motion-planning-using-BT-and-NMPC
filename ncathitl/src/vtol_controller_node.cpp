// vtol_controller_node.cpp

#include <ros/ros.h>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>

#include <mavros_msgs/Altitude.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandVtolTransition.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>

#include <af_to_ros_middleware/WaypointPassed.h>

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <deque>
#include <numeric>
#include <set>
#include <sstream>
#include <string>

namespace afm = af_to_ros_middleware;

constexpr const char* AIRCRAFT_ID = "Aircraft_5";

constexpr double LOOP_HZ           = 20.0;
constexpr int    STREAM_TICKS      = 100;     // setpoints streamed before OFFBOARD (100 at 20 Hz = 5 s)
constexpr double REQUEST_PERIOD_S  = 5.0;     // s: OFFBOARD / arming re-request period

constexpr double CRUISE_ALT_AMSL   = 1220.0;  // m AMSL: takeoff/cruise altitude = altitude of the MPC and mission waypoints
constexpr double WP_RADIUS_M       = 100.0;   // m: waypoint acceptance radius
constexpr double DUP_M             = 1.0;     // m: a passed waypoint this close to the last stored one is not stored again
constexpr double LAND_AFTER_IDLE_S = 30.0;    // s: land only after the queue is empty AND no new passed waypoint came for this long

// takeoff / transition
constexpr double TAKEOFF_TOL_M     = 2.0;     // m: takeoff altitude reached within this
constexpr double FORWARD_M         = 120.0;   // m: forward (west) setpoint before the transition
constexpr double REQUIRED_SPEED_MS = 18.0;    // m/s: FW_AIRSPD_MIN (15) + margin
constexpr double MIN_AVG_VV_MS     = -0.5;    // m/s: no faster sink than this before the transition
constexpr double PREPARE_MAX_S     = 25.0;    // s: transition requested anyway after this long
constexpr size_t VSPEED_HISTORY    = 10;      // samples in the vertical speed average

// landing: straight-ahead deceleration path (FW -> MC)
constexpr double DECEL_A           = 2.0;     // m/s^2: deceleration = PX4 VT_B_DEC_MSS (default 2.0)
constexpr double BT_MARGIN_M       = 50.0;    // m: margin added to the stopping distance v^2 / (2 a)
constexpr double RUNUP_M           = 100.0;   // m: straight run-up before the back-transition (rolls out of the loiter circle)
constexpr double BT_TIMEOUT_S      = 10.0;    // s: back-transition request is re-sent if PX4 is not in MC after this long
constexpr double HOVER_TOL_M       = 5.0;     // m: hover accepted within this distance of the landing point ...
constexpr double HOVER_SPEED_MS    = 1.0;     // ... below this ground speed ...
constexpr double HOVER_HOLD_S      = 3.0;     // ... for this long, then the descent
constexpr double HOVER_MAX_S       = 30.0;    // s: descent anyway after this long in HOVER
constexpr double V_FALLBACK_MS     = 20.0;    // m/s: speed used if no velocity has been received
constexpr double V_CARROT_MIN      = 5.0;     // m/s: carrot never slower than this (until sqrt(2 a d) is lower near the point)

// landing: OFFBOARD descent (MC) over the landing point, then AUTO.LAND for the touchdown
constexpr double DESCEND_TO_M      = 20.0;    // m above the ENU origin (= takeoff ground; flat ground assumed): AUTO.LAND from here
constexpr double DESCENT_RATE      = 3.0;     // m/s: descent of the altitude setpoint; PX4 limits it to MPC_Z_VEL_MAX_DN (raise it in QGC)
constexpr double DESCENT_LEAD_M    = 20.0;    // m: altitude setpoint at most this far below the vehicle
constexpr double LAND_RETRY_S      = 3.0;     // s: AUTO.LAND request re-sent if PX4 is not in AUTO.LAND after this long

constexpr double EARTH_R_M         = 6371000.0;   // m: sphere radius for the duplicate test only


// Local ENU frame (WGS-84), same result as pymap3d.geodetic2enu(lat, lon, 0, lat0, lon0, 0).
// The origin's ECEF position and rotation are computed once.
class EnuFrame
{
public:
  void set(double lat0_deg, double lon0_deg)
  {
    const double lat0 = deg2rad(lat0_deg), lon0 = deg2rad(lon0_deg);
    sin_lat_ = std::sin(lat0); cos_lat_ = std::cos(lat0);
    sin_lon_ = std::sin(lon0); cos_lon_ = std::cos(lon0);
    ecef(lat0_deg, lon0_deg, x0_, y0_, z0_);
  }

  void toEN(double lat_deg, double lon_deg, double& e, double& n) const
  {
    double x, y, z;
    ecef(lat_deg, lon_deg, x, y, z);
    const double dx = x - x0_, dy = y - y0_, dz = z - z0_;
    e = -sin_lon_ * dx + cos_lon_ * dy;
    n = -sin_lat_ * cos_lon_ * dx - sin_lat_ * sin_lon_ * dy + cos_lat_ * dz;
  }

  static double deg2rad(double d) { return d * M_PI / 180.0; }

private:
  static void ecef(double lat_deg, double lon_deg, double& x, double& y, double& z)   // height 0
  {
    constexpr double A  = 6378137.0;                  // WGS-84 semi-major axis (m)
    constexpr double E2 = 6.69437999014e-3;           // WGS-84 first eccentricity squared
    const double lat = deg2rad(lat_deg), lon = deg2rad(lon_deg);
    const double sl = std::sin(lat), cl = std::cos(lat);
    const double N = A / std::sqrt(1.0 - E2 * sl * sl);
    x = N * cl * std::cos(lon);
    y = N * cl * std::sin(lon);
    z = N * (1.0 - E2) * sl;
  }

  double sin_lat_ = 0.0, cos_lat_ = 1.0, sin_lon_ = 0.0, cos_lon_ = 1.0;
  double x0_ = 0.0, y0_ = 0.0, z0_ = 0.0;
};

// Waypoint as received (deg, deg, m AMSL) + its local ENU position, computed once on first use.
struct Wp
{
  double lat = 0.0, lon = 0.0, alt = 0.0;
  std::string name;
  bool   local = false;
  double e = 0.0, n = 0.0, u = 0.0;
};

enum class Phase { WAIT_READY, STREAM, TAKEOFF, PREPARE_TRANSITION, TRANSITIONING, MISSION,
                   APPROACH, BACK_TRANSITION, DECEL, HOVER, DESCEND, LAND, LANDED };

// Landing path: a line from (e0, n0) along the unit track (ue, un), landing point (le, ln) at distance total.
struct Landing
{
  double e0 = 0.0, n0 = 0.0, ue = 1.0, un = 0.0, z = 0.0, total = 0.0, le = 0.0, ln = 0.0;
  double s_c = 0.0, v_c = 0.0, z_c = 0.0;            // carrot position along the line / speed; descent setpoint
  ros::Time bt_req, t_prev, hover_start, land_req, hover_ok_since;
  bool hover_ok = false;                             // hover_ok_since is valid
};

class VtolController
{
public:
  VtolController() : nh_(), pnh_("~")
  {
    sub_state_          = nh_.subscribe("mavros/state", 10, &VtolController::callbackState, this);
    sub_extended_state_ = nh_.subscribe("mavros/extended_state", 10, &VtolController::callbackExtendedState, this);
    sub_wp_passed_      = nh_.subscribe("/wp_passed", 50, &VtolController::callbackWaypointPassed, this);
    sub_gps_            = nh_.subscribe("/mavros/global_position/global", 10, &VtolController::callbackGps, this);
    sub_imu_            = nh_.subscribe("/mavros/imu/data", 10, &VtolController::callbackImu, this);
    sub_altitude_       = nh_.subscribe("/mavros/altitude", 10, &VtolController::callbackAltitude, this);
    sub_velocity_       = nh_.subscribe("/mavros/local_position/velocity_local", 10,
                                        &VtolController::callbackVelocity, this);

    pub_setpoint_ = nh_.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 1);

    client_arming_ = nh_.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    client_mode_   = nh_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    client_vtol_   = nh_.serviceClient<mavros_msgs::CommandVtolTransition>("mavros/cmd/vtol_transition");

    timer_ = nh_.createTimer(ros::Duration(1.0 / LOOP_HZ), &VtolController::onTimer, this);
    ROS_INFO("VTOL Controller node for '%s' initialized. Waiting for vehicle to be ready to arm...", AIRCRAFT_ID);
  }

private:
  // ------------------ Callbacks ------------------ //
  void callbackState(const mavros_msgs::State::ConstPtr& msg) { state_ = *msg; }
  void callbackExtendedState(const mavros_msgs::ExtendedState::ConstPtr& msg) { extended_state_ = *msg; }
  void callbackAltitude(const mavros_msgs::Altitude::ConstPtr& msg) { amsl_ = msg->amsl; has_alt_ = true; }

  void callbackVelocity(const geometry_msgs::TwistStamped::ConstPtr& msg)
  {
    vel_e_ = msg->twist.linear.x;     // ENU: x = east, y = north
    vel_n_ = msg->twist.linear.y;
    has_vel_ = true;
  }

  void callbackImu(const sensor_msgs::Imu::ConstPtr& msg)
  {
    const auto& q = msg->orientation;
    current_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));   // ENU yaw (0 = east, CCW)
    has_imu_ = true;
  }

  void callbackGps(const sensor_msgs::NavSatFix::ConstPtr& msg)
  {
    gps_ = *msg;
    if (!ref_set_ && (msg->status.status >= 2 || (std::fabs(msg->latitude) > 1e-6 && std::fabs(msg->longitude) > 1e-6)))
      setRef(*msg);
  }

  // /wp_passed: the waypoint AgentFly's aircraft has just flown (msg->passed) is appended to the queue.
  // PX4 then slides through the queue in arrival order, so it flies the same path AgentFly flew.
  void callbackWaypointPassed(const afm::WaypointPassed::ConstPtr& msg)
  {
    if (msg->id != AIRCRAFT_ID) return;
    Wp wp;
    if (!toWp(msg->passed, wp)) return;

    if (mission_names_.empty() && !msg->remaining.empty()) storeMissionOnce(wp.name, msg->remaining);

    if (!queue_.empty()) {                                     // skip an exact repeat of the last stored point
      const Wp& last = queue_.back();
      const double dn = EnuFrame::deg2rad(wp.lat - last.lat) * EARTH_R_M;
      const double de = EnuFrame::deg2rad(wp.lon - last.lon) * EARTH_R_M * std::cos(EnuFrame::deg2rad(wp.lat));
      if (std::hypot(dn, de) < DUP_M) return;
    }
    queue_.push_back(wp);
    last_passed_time_ = ros::Time::now();
    has_passed_ = true;
    ROS_INFO("Passed waypoint %s queued (%zu in queue)", wp.name.c_str(), queue_.size());
  }

  // ------------------ Waypoints ------------------ //
  // lat/lon given as 1e7-scaled integers are rescaled; a missing or non-positive altitude becomes the cruise altitude.
  static bool toWp(const afm::Waypoint& w, Wp& out)
  {
    double lat = w.lat, lon = w.lon, alt = w.alt;
    if (std::fabs(lat) > 1e6) lat /= 1e7;
    if (std::fabs(lon) > 1e6) lon /= 1e7;
    if (!std::isfinite(lat) || !std::isfinite(lon)) return false;
    if (!std::isfinite(alt) || alt <= 0.0) alt = CRUISE_ALT_AMSL;
    out.lat = lat; out.lon = lon; out.alt = alt; out.name = w.name;
    return true;
  }

  // Mission = the remaining waypoints of the first /wp_passed.
  void storeMissionOnce(const std::string& passed_name, const std::vector<afm::Waypoint>& remaining)
  {
    std::deque<Wp> mission;
    for (const auto& w : remaining) {
      Wp wp;
      if (toWp(w, wp)) mission.push_back(wp);
    }
    if (mission.empty()) return;

    mission_ = mission;
    mission_names_.clear();
    mission_names_.insert(passed_name);
    std::ostringstream names;
    for (size_t i = 0; i < mission_.size(); ++i) {
      mission_names_.insert(mission_[i].name);
      if (i < 5) names << (i ? ", " : "") << mission_[i].name;
    }
    using_mission_ = true;
    ROS_INFO("Mission stored once: %zu waypoints (%s%s) - flown after the transition",
             mission_.size(), names.str().c_str(), mission_.size() > 5 ? " ..." : "");
  }

  // Leave the mission: continue with the stored passed waypoints. Queued mission waypoints are dropped -
  // PX4 has covered that stretch by flying the mission.
  void switchToQueue(const char* why)
  {
    while (!queue_.empty() && mission_names_.count(queue_.front().name)) queue_.pop_front();
    using_mission_ = false;
    ROS_INFO("Switching from the mission to the passed waypoints (%s); %zu in queue", why, queue_.size());
  }

  // Waypoint (deg, deg, m AMSL) -> local ENU (m); computed once per waypoint.
  const Wp& local(Wp& w) const
  {
    if (!w.local) {
      frame_.toEN(w.lat, w.lon, w.e, w.n);
      w.u = w.alt - ref_amsl_;
      w.local = true;
    }
    return w;
  }

  // Head waypoint of buf counts as reached when the aircraft is within WP_RADIUS_M of it OR has passed it along
  // the path to the next waypoint (beyond the line through the head, perpendicular to head -> next). Without the
  // second test a waypoint missed by more than WP_RADIUS_M (e.g. cut in a tight avoidance turn) stays the setpoint
  // and the fixed-wing turns back to it: a loop.
  bool wpReached(std::deque<Wp>& buf, double e, double n) const
  {
    const Wp& h = local(buf[0]);
    if (std::hypot(h.e - e, h.n - n) < WP_RADIUS_M) return true;
    if (buf.size() < 2) return false;
    const Wp& nx = local(buf[1]);
    return (e - h.e) * (nx.e - h.e) + (n - h.n) * (nx.n - h.n) > 0.0;
  }

  // ------------------ Helpers ------------------ //
  void setRef(const sensor_msgs::NavSatFix& msg)
  {
    // Horizontal ENU origin from the first GPS fix. Vertical: AMSL (/mavros/altitude), because the waypoints are
    // AMSL and NavSatFix.altitude is the WGS-84 ellipsoid height (~30 m different here).
    if (!has_alt_ || !std::isfinite(amsl_)) {
      ROS_WARN_THROTTLE(5, "Waiting for /mavros/altitude (AMSL) to set the ENU origin...");
      return;
    }
    frame_.set(msg.latitude, msg.longitude);
    ref_amsl_ = amsl_;
    ref_set_  = true;
    ROS_INFO("ENU origin: LAT %.8f, LON %.8f, ALT %.1f m AMSL", msg.latitude, msg.longitude, ref_amsl_);
  }

  bool isReadyToArm() const
  {
    if (!state_.connected) { ROS_WARN_THROTTLE(5, "Waiting for FCU connection..."); return false; }
    if (!ref_set_)         { ROS_WARN_THROTTLE(5, "Waiting for GPS reference origin and AMSL altitude..."); return false; }
    if (!has_imu_)         { ROS_WARN_THROTTLE(5, "Waiting for IMU data / estimator..."); return false; }
    return true;
  }

  // Ground speed and unit track vector (E, N); falls back to the IMU yaw if no velocity has been received.
  double groundVelocity(double& ue, double& un) const
  {
    const double v = has_vel_ ? std::hypot(vel_e_, vel_n_) : V_FALLBACK_MS;
    if (has_vel_ && v > 1.0) { ue = vel_e_ / v; un = vel_n_ / v; }
    else                     { ue = std::cos(current_yaw_); un = std::sin(current_yaw_); }
    return v;
  }

  static double stopDistance(double v) { return v * v / (2.0 * DECEL_A) + BT_MARGIN_M; }

  // Horizontal and vertical speed from consecutive ENU positions.
  void getSpeeds(double e, double n, double u, const ros::Time& now, double& hor, double& vert, bool& has_vert)
  {
    hor = 0.0; vert = 0.0; has_vert = false;
    if (has_prev_) {
      const double dt = (now - prev_time_).toSec();
      if (dt > 0.0) {
        hor  = std::hypot(e - prev_e_, n - prev_n_) / dt;
        vert = (u - prev_u_) / dt;
        has_vert = true;
      }
    }
    prev_e_ = e; prev_n_ = n; prev_u_ = u; prev_time_ = now; has_prev_ = true;
  }

  void setYaw(double yaw)
  {
    auto& o = target_pose_.pose.orientation;
    o.x = 0.0; o.y = 0.0; o.z = std::sin(0.5 * yaw); o.w = std::cos(0.5 * yaw);
    pub_setpoint_.publish(target_pose_);
  }

  void setTarget(double e, double n, double z)
  {
    target_pose_.pose.position.x = e;
    target_pose_.pose.position.y = n;
    target_pose_.pose.position.z = z;
  }

  void requestMode(const char* mode)
  {
    mavros_msgs::SetMode srv;
    srv.request.custom_mode = mode;
    if (client_mode_.call(srv)) ROS_INFO("%s requested. Mode sent: %d", mode, static_cast<int>(srv.response.mode_sent));
    else                        ROS_ERROR("Failed to set mode to %s", mode);
  }

  void requestAutoLand(const ros::Time& now)
  {
    requestMode("AUTO.LAND");
    land_.land_req = now;
  }

  bool sendVtolTransition(uint8_t state)
  {
    mavros_msgs::CommandVtolTransition srv;
    srv.request.state = state;
    if (!client_vtol_.call(srv)) {
      ROS_ERROR("VTOL transition service call failed.");
      return false;
    }
    if (srv.response.success) ROS_INFO("VTOL transition request accepted (state=%d).", static_cast<int>(state));
    else                      ROS_WARN("VTOL transition request rejected. Result code: %d", static_cast<int>(srv.response.result));
    return srv.response.success;
  }

  // Landing point straight ahead on the current track, far enough for run-up + deceleration.
  void startLanding(double e, double n, double z)
  {
    double ue, un;
    const double v = groundVelocity(ue, un);
    land_ = Landing();
    land_.e0 = e; land_.n0 = n; land_.ue = ue; land_.un = un; land_.z = z;
    land_.total = RUNUP_M + stopDistance(v);
    land_.le = e + ue * land_.total;
    land_.ln = n + un * land_.total;
    ROS_INFO("Landing: ground speed %.1f m/s, landing point %.0f m ahead on the current track "
             "(run-up %.0f m + stopping %.0f m)", v, land_.total, RUNUP_M, stopDistance(v));
    phase_ = Phase::APPROACH;
  }

  // ------------------ Main loop (LOOP_HZ) ------------------ //
  void onTimer(const ros::TimerEvent&)
  {
    const ros::Time now = ros::Time::now();

    if (phase_ == Phase::WAIT_READY) {
      if (!isReadyToArm()) return;
      ROS_INFO("Streaming setpoints for 5 seconds before entering OFFBOARD mode...");
      phase_ = Phase::STREAM;
    }
    if (phase_ == Phase::STREAM) {                         // current position (origin) as the initial setpoint
      geometry_msgs::PoseStamped initial_pose;
      initial_pose.header.frame_id = "map";
      initial_pose.header.stamp = now;
      pub_setpoint_.publish(initial_pose);
      if (++stream_ticks_ < STREAM_TICKS) return;

      ROS_INFO("Setpoint streaming complete. Starting main control loop.");
      takeoff_height_ = CRUISE_ALT_AMSL - ref_amsl_;       // local ENU z of CRUISE_ALT_AMSL
      ROS_INFO("Takeoff/cruise: %.0f m AMSL = %.0f m above the origin", CRUISE_ALT_AMSL, takeoff_height_);
      target_pose_ = geometry_msgs::PoseStamped();
      target_pose_.header.frame_id = "map";
      target_pose_.pose.position.z = takeoff_height_;
      phase_ = Phase::TAKEOFF;
      return;                                              // the next tick starts the control loop
    }

    // Mode and arming: only until the touchdown is handed to AUTO.LAND (otherwise OFFBOARD is re-requested after
    // AUTO.LAND -> climb back to the setpoint, and the vehicle is re-armed after the auto-disarm on the ground)
    const bool handed_over = (phase_ == Phase::LAND || phase_ == Phase::LANDED);
    if (!handed_over && (now - last_request_).toSec() > REQUEST_PERIOD_S) {
      if (state_.mode != "OFFBOARD") {
        mavros_msgs::SetMode srv;
        srv.request.custom_mode = "OFFBOARD";
        if (client_mode_.call(srv)) ROS_INFO("OFFBOARD mode enabled");
        else                        ROS_ERROR("Failed to call set_mode");
        last_request_ = now;
      } else if (!state_.armed) {
        mavros_msgs::CommandBool srv;
        srv.request.value = true;
        if (client_arming_.call(srv)) ROS_INFO("Vehicle armed");
        else                          ROS_ERROR("Failed to call arming service");
        last_request_ = now;
      }
    }

    if (state_.armed) {
      double ce, cn;
      frame_.toEN(gps_.latitude, gps_.longitude, ce, cn);
      const double cu = amsl_ - ref_amsl_;                 // same vertical reference as the targets
      ROS_INFO_THROTTLE(1, "Current ENU: E=%.1f, N=%.1f, U=%.1f", ce, cn, cu);

      switch (phase_) {
        case Phase::TAKEOFF:            stepTakeoff(ce, cn, cu, now);    break;
        case Phase::PREPARE_TRANSITION: stepPrepareTransition(ce, cn, cu, now); break;
        case Phase::TRANSITIONING:
          if (extended_state_.vtol_state == mavros_msgs::ExtendedState::VTOL_STATE_FW) {
            ROS_INFO("Transition to fixed-wing successful!");
            phase_ = Phase::MISSION;
          }
          break;
        case Phase::MISSION:            stepMission(ce, cn, now);        break;
        case Phase::APPROACH:           stepApproach(ce, cn, now);       break;
        case Phase::BACK_TRANSITION:    stepBackTransition(ce, cn, now); break;
        case Phase::DECEL:              stepDecel(ce, cn, now);          break;
        case Phase::HOVER:              stepHover(ce, cn, cu, now);      break;
        case Phase::DESCEND:            stepDescend(cu, now);            break;
        case Phase::LAND:               stepLand(now);                   break;
        default: break;
      }
    }

    // Publish the target pose on every tick (not after the landing is handed to AUTO.LAND)
    if (phase_ != Phase::LAND && phase_ != Phase::LANDED) {
      target_pose_.header.stamp = now;
      pub_setpoint_.publish(target_pose_);
    }
  }

  // 1. TAKEOFF: climb vertically, then a forward (west) setpoint to build up speed for the transition.
  void stepTakeoff(double ce, double cn, double cu, const ros::Time& now)
  {
    target_pose_.pose.position.z = takeoff_height_;
    if (std::fabs(cu - takeoff_height_) >= TAKEOFF_TOL_M) return;

    ROS_INFO("Takeoff altitude reached. Preparing for transition.");
    target_pose_.pose.position.x = ce - FORWARD_M;        // negative = west
    target_pose_.pose.position.y = cn;
    const double desired_yaw = std::atan2(0.0, -FORWARD_M);
    setYaw(desired_yaw);
    const double yaw_error = std::fabs(std::atan2(std::sin(desired_yaw - current_yaw_), std::cos(desired_yaw - current_yaw_)));
    ROS_INFO("Desired yaw: %.1f, Current yaw: %.1f, Error: %.1f",
             desired_yaw * 180.0 / M_PI, current_yaw_ * 180.0 / M_PI, yaw_error * 180.0 / M_PI);
    phase_ = Phase::PREPARE_TRANSITION;
    prepare_start_ = now;
  }

  // 2. PREPARE_TRANSITION: hold the forward setpoint until fast enough and not sinking (or timeout).
  void stepPrepareTransition(double ce, double cn, double cu, const ros::Time& now)
  {
    double hor, vu;
    bool has_vu;
    getSpeeds(ce, cn, cu, now, hor, vu, has_vu);
    if (has_vu) {
      vspeed_history_.push_back(vu);
      if (vspeed_history_.size() > VSPEED_HISTORY) vspeed_history_.pop_front();
    }
    const double avg_vv = vspeed_history_.empty() ? 0.0 :
        std::accumulate(vspeed_history_.begin(), vspeed_history_.end(), 0.0) / vspeed_history_.size();
    ROS_INFO_THROTTLE(1, "Hor speed=%.1f m/s, Vert speed=%.1f m/s", hor, avg_vv);

    if ((hor >= REQUIRED_SPEED_MS && avg_vv > MIN_AVG_VV_MS) || (now - prepare_start_).toSec() > PREPARE_MAX_S) {
      ROS_INFO("Criteria met (or timeout). Sending FW transition request.");
      sendVtolTransition(mavros_msgs::CommandVtolTransition::Request::STATE_FW);
      phase_ = Phase::TRANSITIONING;
    }
  }

  // 3. MISSION: the mission right after the transition, then the passed waypoints. The last point stays the
  // setpoint (PX4 circles it) until AgentFly passes the next one; landing only when nothing new came for
  // LAND_AFTER_IDLE_S (the stream has ended).
  void stepMission(double ce, double cn, const ros::Time& now)
  {
    if (using_mission_ && std::any_of(queue_.begin(), queue_.end(),
                                      [this](const Wp& w) { return !mission_names_.count(w.name); }))
      switchToQueue("AgentFly passed a non-mission waypoint");

    std::deque<Wp>& buf = using_mission_ ? mission_ : queue_;
    while (buf.size() > 1 && wpReached(buf, ce, cn)) buf.pop_front();   // slide: drop reached/passed points
    if (buf.empty()) {
      ROS_INFO_THROTTLE(1, "No waypoints. Waiting for mission data...");
      return;
    }

    const Wp& head = local(buf.front());
    const double dist = std::hypot(head.e - ce, head.n - cn);
    ROS_INFO_THROTTLE(2, "Distance to %s: %.1f m (%s; %zu left, %zu queued)", head.name.empty() ? "waypoint" : head.name.c_str(),
                      dist, using_mission_ ? "mission" : "passed", buf.size(), queue_.size());
    setTarget(head.e, head.n, head.u);                     // PX4 FW guidance flies to it at trim airspeed
    if (dist >= WP_RADIUS_M) return;

    if (using_mission_) {
      if (buf.size() > 1) buf.pop_front();
      else switchToQueue("end of the mission reached");
      return;
    }

    const double target_u = head.u;
    if (queue_.size() > 1) queue_.pop_front();
    const bool idle = !has_passed_ || (now - last_passed_time_).toSec() > LAND_AFTER_IDLE_S;
    if (queue_.size() <= 1 && idle) {
      queue_.clear();
      ROS_INFO("Final waypoint reached: starting the landing path (FW -> MC).");
      startLanding(ce, cn, target_u);
    }
  }

  // LANDING 1: APPROACH (FW) - straight run-up to the back-transition distance.
  void stepApproach(double ce, double cn, const ros::Time& now)
  {
    setTarget(land_.le, land_.ln, land_.z);
    double ue, un;
    const double v = groundVelocity(ue, un);
    const double d = std::hypot(land_.le - ce, land_.ln - cn);
    ROS_INFO_THROTTLE(1, "APPROACH: %.0f m to landing point, back-transition at %.0f m (%.1f m/s)",
                      d, stopDistance(v), v);
    if (d <= stopDistance(v)) {
      ROS_INFO("Back-transition requested (FW -> MC).");
      sendVtolTransition(mavros_msgs::CommandVtolTransition::Request::STATE_MC);
      land_.bt_req = now;
      phase_ = Phase::BACK_TRANSITION;
    }
  }

  // LANDING 2: BACK_TRANSITION - setpoint stays on the landing point, decelerating on the line.
  void stepBackTransition(double ce, double cn, const ros::Time& now)
  {
    setTarget(land_.le, land_.ln, land_.z);
    if (extended_state_.vtol_state == mavros_msgs::ExtendedState::VTOL_STATE_MC) {
      double ue, un;
      const double v = groundVelocity(ue, un);
      // carrot starts at the aircraft's position projected on the line, at its current speed
      const double proj = (ce - land_.e0) * land_.ue + (cn - land_.n0) * land_.un;
      land_.s_c = std::min(std::max(proj, 0.0), land_.total);
      land_.v_c = v;
      land_.t_prev = now;
      ROS_INFO("MC mode reached at %.1f m/s, %.0f m before the landing point: decelerating.", v, land_.total - land_.s_c);
      phase_ = Phase::DECEL;
    } else if ((now - land_.bt_req).toSec() > BT_TIMEOUT_S) {
      ROS_WARN("Not in MC yet: back-transition request re-sent.");
      sendVtolTransition(mavros_msgs::CommandVtolTransition::Request::STATE_MC);
      land_.bt_req = now;
    }
  }

  // LANDING 3: DECEL (MC) - carrot slides along the line, speed sqrt(2 a d) -> 0 at the point.
  void stepDecel(double ce, double cn, const ros::Time& now)
  {
    const double dt = std::max((now - land_.t_prev).toSec(), 0.0);
    land_.t_prev = now;
    const double d_left = std::max(land_.total - land_.s_c, 0.0);
    land_.v_c = std::min(std::max(land_.v_c, V_CARROT_MIN), std::sqrt(2.0 * DECEL_A * d_left));
    land_.s_c = std::min(land_.s_c + land_.v_c * dt, land_.total);
    const double proj = (ce - land_.e0) * land_.ue + (cn - land_.n0) * land_.un;
    land_.s_c = std::min(std::max(land_.s_c, proj), land_.total);     // never pull the aircraft backwards
    setTarget(land_.e0 + land_.ue * land_.s_c, land_.n0 + land_.un * land_.s_c, land_.z);
    ROS_INFO_THROTTLE(1, "DECEL: carrot %.0f m before the landing point, carrot speed %.1f m/s",
                      land_.total - land_.s_c, land_.v_c);
    if (land_.s_c >= land_.total - 0.5) {
      land_.hover_start = now;
      phase_ = Phase::HOVER;
    }
  }

  // LANDING 4: HOVER over the landing point, then the descent.
  void stepHover(double ce, double cn, double cu, const ros::Time& now)
  {
    setTarget(land_.le, land_.ln, land_.z);
    double ue, un;
    const double v = groundVelocity(ue, un);
    const double d = std::hypot(land_.le - ce, land_.ln - cn);
    if (d < HOVER_TOL_M && v < HOVER_SPEED_MS) {
      if (!land_.hover_ok) { land_.hover_ok_since = now; land_.hover_ok = true; }
    } else {
      land_.hover_ok = false;
    }
    const bool settled  = land_.hover_ok && (now - land_.hover_ok_since).toSec() >= HOVER_HOLD_S;
    const bool too_long = (now - land_.hover_start).toSec() > HOVER_MAX_S;
    ROS_INFO_THROTTLE(1, "HOVER: %.1f m from the landing point, %.1f m/s", d, v);
    if (!settled && !too_long) return;

    if (!settled) ROS_WARN("Hover not settled within the time limit: descending anyway.");
    land_.z_c = cu;                                       // descent starts from the current height
    land_.t_prev = now;
    ROS_INFO("Descending in OFFBOARD from %.0f m to %.0f m at up to %.1f m/s.", cu, DESCEND_TO_M, DESCENT_RATE);
    phase_ = Phase::DESCEND;
  }

  // LANDING 5: DESCEND (MC, OFFBOARD) - altitude setpoint ramps down over the landing point.
  void stepDescend(double cu, const ros::Time& now)
  {
    const double dt = std::max((now - land_.t_prev).toSec(), 0.0);
    land_.t_prev = now;
    land_.z_c = std::max(land_.z_c - DESCENT_RATE * dt, DESCEND_TO_M);
    land_.z_c = std::max(land_.z_c, cu - DESCENT_LEAD_M);
    setTarget(land_.le, land_.ln, land_.z_c);
    ROS_INFO_THROTTLE(2, "DESCEND: %.0f m, setpoint %.0f m", cu, land_.z_c);
    if (cu <= DESCEND_TO_M + 2.0) {
      ROS_INFO("Low altitude reached: AUTO.LAND for the touchdown.");
      requestAutoLand(now);
      phase_ = Phase::LAND;
    }
  }

  // LANDING 6: LAND (AUTO.LAND) - PX4 lands and disarms; re-request if the mode did not change.
  void stepLand(const ros::Time& now)
  {
    if (extended_state_.landed_state == mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND) {
      ROS_INFO("Landed (on ground).");
      phase_ = Phase::LANDED;
    } else if (state_.mode != "AUTO.LAND" && (now - land_.land_req).toSec() > LAND_RETRY_S) {
      ROS_WARN("Mode is %s, not AUTO.LAND: request re-sent.", state_.mode.c_str());
      requestAutoLand(now);
    }
  }

  // ------------------ Members ------------------ //
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Subscriber sub_state_;
  ros::Subscriber sub_extended_state_;
  ros::Subscriber sub_wp_passed_;
  ros::Subscriber sub_gps_;
  ros::Subscriber sub_imu_;
  ros::Subscriber sub_altitude_;
  ros::Subscriber sub_velocity_;
  ros::Publisher  pub_setpoint_;
  ros::ServiceClient client_arming_;
  ros::ServiceClient client_mode_;
  ros::ServiceClient client_vtol_;
  ros::Timer      timer_;

  // vehicle state
  mavros_msgs::State         state_;
  mavros_msgs::ExtendedState extended_state_;
  sensor_msgs::NavSatFix     gps_;
  double amsl_ = 0.0;           bool has_alt_ = false;
  double vel_e_ = 0.0, vel_n_ = 0.0; bool has_vel_ = false;
  double current_yaw_ = 0.0;    bool has_imu_ = false;

  // ENU origin
  EnuFrame frame_;
  double   ref_amsl_ = 0.0;
  bool     ref_set_  = false;

  // flight
  Phase phase_ = Phase::WAIT_READY;
  geometry_msgs::PoseStamped target_pose_;
  int       stream_ticks_   = 0;
  double    takeoff_height_ = 0.0;
  ros::Time last_request_;
  ros::Time prepare_start_;
  std::deque<double> vspeed_history_;
  double    prev_e_ = 0.0, prev_n_ = 0.0, prev_u_ = 0.0;
  ros::Time prev_time_;
  bool      has_prev_ = false;

  // waypoints
  std::deque<Wp>        queue_;            // passed waypoints, in arrival order
  std::deque<Wp>        mission_;          // the mission (remaining part), stored once from the first /wp_passed
  std::set<std::string> mission_names_;    // names of the mission waypoints
  bool      using_mission_ = false;        // true: PX4 flies the mission until AgentFly passes a non-mission waypoint
  ros::Time last_passed_time_;             // time the last passed waypoint arrived
  bool      has_passed_ = false;

  Landing land_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "vtol_controller", ros::init_options::AnonymousName);
  VtolController controller;
  ros::spin();
  return 0;
}
