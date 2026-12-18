#!/usr/bin/env python3
import rospy
import pymap3d as pm
import math
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
import tf.transformations
from mavros_msgs.msg import State, ExtendedState, Altitude
from sensor_msgs.msg import Imu, NavSatFix
from tf.transformations import euler_from_quaternion
from mavros_msgs.srv import CommandBool, SetMode, CommandVtolTransition
from mavros_msgs.srv import CommandVtolTransition, CommandVtolTransitionRequest
from af_to_ros_middleware.msg import UpdateExternalAircraftPosition, WaypointPassed
import threading
from collections import deque
from std_msgs.msg import String

CRUISE_ALT_AMSL = 1220.0   # m AMSL: takeoff/cruise altitude = altitude of the MPC and mission waypoints
WP_RADIUS_M = 100.0        # m: waypoint acceptance radius
DUP_M = 1.0                # m: a passed waypoint this close to the last stored one is not stored again
LAND_AFTER_IDLE_S = 30.0   # s: land only after the queue is empty AND no new passed waypoint came for this long
# --- landing: straight-ahead deceleration path (FW -> MC) ---
DECEL_A = 2.0              # m/s^2: deceleration = PX4 VT_B_DEC_MSS (default 2.0)
BT_MARGIN_M = 50.0         # m: margin added to the stopping distance v^2 / (2 a)
RUNUP_M = 100.0            # m: straight run-up before the back-transition (rolls out of the loiter circle)
BT_TIMEOUT_S = 10.0        # s: back-transition request is re-sent if PX4 is not in MC after this long
HOVER_TOL_M = 5.0          # m: hover accepted within this distance of the landing point ...
HOVER_SPEED_MS = 1.0       # ... below this ground speed ...
HOVER_HOLD_S = 3.0         # ... for this long, then AUTO.LAND
HOVER_MAX_S = 30.0         # s: AUTO.LAND anyway after this long in HOVER
V_FALLBACK_MS = 20.0       # m/s: speed used if no velocity has been received
V_CARROT_MIN = 5.0         # m/s: carrot never slower than this (until sqrt(2 a d) is lower near the point)
# --- landing: OFFBOARD descent (MC) over the landing point, then AUTO.LAND for the touchdown ---
DESCEND_TO_M = 20.0        # m above the ENU origin (= takeoff ground; flat ground assumed): AUTO.LAND from here
DESCENT_RATE = 3.0         # m/s: descent of the altitude setpoint; PX4 limits it to MPC_Z_VEL_MAX_DN (raise it in QGC)
LAND_RETRY_S = 3.0         # s: AUTO.LAND request re-sent if PX4 is not in AUTO.LAND after this long


class VtolController:
    def __init__(self):
        rospy.init_node('vtol_controller', anonymous=True)
        self.rate = rospy.Rate(20.0)

        self.aircraft_id = "Aircraft_5"
        self.current_state = State()
        self.extended_state = ExtendedState()
        self.current_gps = NavSatFix()
        self.current_imu = None
        self.target_pose = PoseStamped()

        self.flight_phase = "INIT"
        self.target_pose_buffer = deque()
        self.ref_set = False
        self.first_waypoint_received = False
        self.prev_en = None
        self.prev_time = None
        self.vspeed_history = deque(maxlen=10)   
        self.current_yaw = 0.0
        self.new_trajectory = False
        self.waypoints_received = False
        self.last_passed_time = None        # time the last passed waypoint arrived (ROS time)
        self.mission_buf = deque()          # the mission (remaining part), stored once from the first /wp_passed
        self.mission_names = set()          # names of the mission waypoints
        self.using_mission = False          # True: PX4 flies the mission (after the transition) ...
                                            # ... until AgentFly passes a waypoint that is not on the mission
        self.buf_lock = threading.Lock()    # waypoint buffer is written by callbacks and read by the main loop
        self.current_alt = None             # mavros_msgs/Altitude (amsl used)
        self.vel_enu = None                 # (vE, vN) ground velocity from mavros (m/s)
        self.land = {}                      # landing path state (line, landing point, carrot, timers)
        self.ref_amsl = None                # AMSL altitude of the ENU origin (m)
        self.external_publish_timer = rospy.Time(0)

        # Subscribers
        rospy.Subscriber('mavros/state', State, self.state_cb)
        rospy.Subscriber('mavros/extended_state', ExtendedState, self.extended_state_cb)
        rospy.Subscriber('/wp_passed', WaypointPassed, self.waypoint_update_cb)
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, self.gps_cb)
        rospy.Subscriber('/mavros/imu/data', Imu, self.imu_cb)
        rospy.Subscriber('/start_track', String, self.start_tracking_cb)
        rospy.Subscriber('/mavros/altitude', Altitude, self.altitude_cb)              # AMSL altitude
        rospy.Subscriber('/mavros/local_position/velocity_local', TwistStamped, self.velocity_cb)   # ENU velocity
        

        # Publishers
        self.setpoint_pub = rospy.Publisher('mavros/setpoint_position/local', PoseStamped, queue_size=1)
        self.vel_pub = rospy.Publisher('mavros/setpoint_velocity/cmd_vel', TwistStamped, queue_size=1)

        self.external_pub = rospy.Publisher('/external_aircraft_position', UpdateExternalAircraftPosition, queue_size=1)

        # Services
        self.arming_client = rospy.ServiceProxy('mavros/cmd/arming', CommandBool)
        self.set_mode_client = rospy.ServiceProxy('mavros/set_mode', SetMode)
        self.vtol_transition_client = rospy.ServiceProxy('mavros/cmd/vtol_transition', CommandVtolTransition)

        self.last_request = rospy.Time(0)
        rospy.loginfo(f"VTOL Controller node for '{self.aircraft_id}' initialized.")

    # ------------------ Callbacks ------------------ #
    def state_cb(self, msg):
        self.current_state = msg

    def extended_state_cb(self, msg):
        self.extended_state = msg

    def gps_cb(self, msg):
        self.current_gps = msg
        if not self.ref_set:
            try:
                status_obj = getattr(msg, 'status', None)
                if status_obj and hasattr(status_obj, 'status') and status_obj.status >= 2:
                    self.set_ref(msg)
                elif abs(msg.latitude) > 1e-6 and abs(msg.longitude) > 1e-6:
                    self.set_ref(msg)
            except Exception as e:
                rospy.logwarn_throttle(10, f"Exception checking GPS for ENU origin: {e}")

    def set_ref(self, msg):
        # Horizontal ENU origin from the first GPS fix. Vertical: AMSL (/mavros/altitude), because the waypoints are
        # AMSL and NavSatFix.altitude is the WGS-84 ellipsoid height (~30 m different here).
        if self.current_alt is None or not math.isfinite(self.current_alt.amsl):
            rospy.logwarn_throttle(5, "Waiting for /mavros/altitude (AMSL) to set the ENU origin...")
            return
        self.ref_lat = float(msg.latitude)
        self.ref_lon = float(msg.longitude)
        self.ref_amsl = float(self.current_alt.amsl)
        self.ref_alt = self.ref_amsl
        self.ref_set = True
        rospy.loginfo(f"ENU origin: LAT {self.ref_lat}, LON {self.ref_lon}, ALT {self.ref_amsl:.1f} m AMSL")

    def altitude_cb(self, msg):
        self.current_alt = msg

    def velocity_cb(self, msg):
        self.vel_enu = (msg.twist.linear.x, msg.twist.linear.y)   # ENU: x = east, y = north

    def ground_velocity(self):
        """(speed, unit track vector (E, N)); falls back to the IMU yaw if no velocity has been received."""
        if self.vel_enu is not None:
            v = math.hypot(*self.vel_enu)
            if v > 1.0:
                return v, (self.vel_enu[0] / v, self.vel_enu[1] / v)
        return (math.hypot(*self.vel_enu) if self.vel_enu else V_FALLBACK_MS,
                (math.cos(self.current_yaw), math.sin(self.current_yaw)))

    @staticmethod
    def stop_distance(v):
        return v * v / (2.0 * DECEL_A) + BT_MARGIN_M

    def start_landing(self, e, n, z):
        """Option A: landing point straight ahead on the current track, far enough for run-up + deceleration."""
        v, (ue, un) = self.ground_velocity()
        d_total = RUNUP_M + self.stop_distance(v)
        self.land = {"e0": e, "n0": n, "ue": ue, "un": un, "z": z, "total": d_total,
                     "le": e + ue * d_total, "ln": n + un * d_total, "bt_req": None, "s_c": None,
                     "v_c": None, "t_prev": None, "hover_ok_since": None, "hover_start": None}
        rospy.loginfo(f"Landing: ground speed {v:.1f} m/s, landing point {d_total:.0f} m ahead on the current track "
                      f"(run-up {RUNUP_M:.0f} m + stopping {self.stop_distance(v):.0f} m)")
        self.flight_phase = "APPROACH"

    def set_landing_setpoint(self, e, n, z=None):
        self.target_pose.pose.position.x = e
        self.target_pose.pose.position.y = n
        self.target_pose.pose.position.z = self.land["z"] if z is None else z   # cruise altitude until DESCEND

    def request_auto_land(self, now):
        try:
            resp = self.set_mode_client(custom_mode='AUTO.LAND')
            rospy.loginfo(f"AUTO.LAND requested. Response: {resp}")
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to set mode to AUTO.LAND: {e}")
        self.land["land_req"] = now

    def wp_reached(self, buf, e, n):
        """Head waypoint of buf counts as reached when the aircraft is within WP_RADIUS_M of it OR has passed it along
        the path to the next waypoint (beyond the line through the head, perpendicular to head -> next). Without the
        second test a waypoint missed by more than WP_RADIUS_M (e.g. cut in a tight avoidance turn) stays the setpoint
        and the fixed-wing turns back to it: a loop."""
        he, hn, _ = self.wp_to_enu(*buf[0][:3])
        if math.hypot(he - e, hn - n) < WP_RADIUS_M:
            return True
        if len(buf) < 2:
            return False
        ne, nn, _ = self.wp_to_enu(*buf[1][:3])
        return (e - he) * (ne - he) + (n - hn) * (nn - hn) > 0.0

    def wp_to_enu(self, lat, lon, alt_amsl):
        """Waypoint (deg, deg, m AMSL) -> local ENU (m) relative to the origin; height = AMSL difference."""
        e, n, _ = pm.geodetic2enu(lat, lon, 0.0, self.ref_lat, self.ref_lon, 0.0)
        return e, n, alt_amsl - self.ref_amsl

    def imu_cb(self, msg):
        self.current_imu = msg
        q = msg.orientation
        self.current_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]   # ENU yaw (0 = east, CCW)
    def get_speeds(self, e, n, u, now):
        """Horizontal and vertical speed from consecutive ENU positions."""
        hor_speed, vert_speed = 0.0, None
        if self.prev_en is not None and self.prev_time is not None:
            dt = (now - self.prev_time).to_sec()
            if dt > 0:
                hor_speed = math.hypot(e - self.prev_en[0], n - self.prev_en[1]) / dt
                vert_speed = (u - self.prev_en[2]) / dt
        self.prev_en = (e, n, u)
        self.prev_time = now
        return hor_speed, vert_speed


    def set_yaw(self, yaw_rad):
        q = tf.transformations.quaternion_from_euler(0, 0, yaw_rad)
        self.target_pose.pose.orientation.x = q[0]
        self.target_pose.pose.orientation.y = q[1]
        self.target_pose.pose.orientation.z = q[2]
        self.target_pose.pose.orientation.w = q[3]
        self.setpoint_pub.publish(self.target_pose)

    def start_tracking_cb(self, msg):
        if msg.data == "new_plan":
            self.new_trajectory = True
            rospy.loginfo("New trajectory plan received.")
    def waypoint_update_cb(self, msg):
        """/wp_passed: the waypoint AgentFly's Aircraft_5 has just flown (msg.passed) is appended to the queue.
        PX4 then slides through the queue in arrival order, so it flies the same path AgentFly flew."""
        if msg.id != self.aircraft_id:
            return
        wp = getattr(msg, 'passed', None)
        if wp is None:
            return
        try:
            lat, lon = float(wp.lat), float(wp.lon)
            alt = float(wp.alt) if wp.alt is not None else CRUISE_ALT_AMSL
            if abs(lat) > 1e6: lat /= 1e7
            if abs(lon) > 1e6: lon /= 1e7
            if not (math.isfinite(lat) and math.isfinite(lon)):
                return
            if not (math.isfinite(alt) and alt > 0.0):
                alt = CRUISE_ALT_AMSL
            name = str(getattr(wp, 'name', ''))
            with self.buf_lock:
                if not self.mission_names and getattr(msg, 'remaining', None):
                    self.store_mission_once(name, msg.remaining)
                if self.target_pose_buffer:                      # skip an exact repeat of the last stored point
                    plat, plon = self.target_pose_buffer[-1][:2]
                    dn = math.radians(lat - plat) * 6371000.0
                    de = math.radians(lon - plon) * 6371000.0 * math.cos(math.radians(lat))
                    if math.hypot(dn, de) < DUP_M:
                        return
                self.target_pose_buffer.append((lat, lon, alt, name))
                n = len(self.target_pose_buffer)
                self.waypoints_received = True
            self.last_passed_time = rospy.Time.now()
            rospy.loginfo(f"Passed waypoint {name} queued ({n} in queue)")
        except Exception as e:
            rospy.logerr(f"Error processing passed waypoint: {e}")

    def store_mission_once(self, passed_name, remaining):
        """Mission = the remaining waypoints of the first /wp_passed (called with buf_lock held)."""
        mission = []
        for w in remaining:
            try:
                lat, lon = float(w.lat), float(w.lon)
                alt = float(w.alt) if w.alt is not None else CRUISE_ALT_AMSL
            except (TypeError, ValueError):
                continue
            if abs(lat) > 1e6: lat /= 1e7
            if abs(lon) > 1e6: lon /= 1e7
            if not (math.isfinite(lat) and math.isfinite(lon)):
                continue
            if not (math.isfinite(alt) and alt > 0.0):
                alt = CRUISE_ALT_AMSL
            mission.append((lat, lon, alt, str(getattr(w, 'name', ''))))
        if not mission:
            return
        self.mission_buf = deque(mission)
        self.mission_names = {passed_name} | {m[3] for m in mission}
        self.using_mission = True
        rospy.loginfo(f"Mission stored once: {len(mission)} waypoints ({', '.join(m[3] for m in mission[:5])}"
                      f"{' ...' if len(mission) > 5 else ''}) - flown after the transition")

    def switch_to_queue(self, why):
        """Leave the mission: continue with the stored passed waypoints (called with buf_lock held). Queued
        mission waypoints are dropped - PX4 has covered that stretch by flying the mission."""
        while self.target_pose_buffer and self.target_pose_buffer[0][3] in self.mission_names:
            self.target_pose_buffer.popleft()
        self.using_mission = False
        rospy.loginfo(f"Switching from the mission to the passed waypoints ({why}); "
                      f"{len(self.target_pose_buffer)} in queue")


    def publish_external_position(self):
        """Publish HIL-computed trajectory points to an external system."""
        if (rospy.Time.now() - self.external_publish_timer) < rospy.Duration(0.01): # Publish at ~100Hz
            return
        self.external_publish_timer = rospy.Time.now()

        lat, lon, alt = self.current_gps.latitude, self.current_gps.longitude, self.current_gps.altitude
        q = self.current_imu.orientation
        roll, pitch, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.current_yaw = yaw

        msg = UpdateExternalAircraftPosition()
        msg.id = self.aircraft_id + "_EXTERNAL"
        msg.lat, msg.lon, msg.alt = lat, lon, alt
        
        heading_deg = (90.0 - math.degrees(yaw)) % 360.0   # ENU yaw -> compass heading (0 = north, clockwise)
        msg.heading = heading_deg
        #msg.pitch = max(min(math.degrees(pitch), 20.0), -20.0)
        msg.roll = max(min(math.degrees(roll), 70.0), -70.0)
        msg.pitch = math.degrees(pitch)
        #msg.roll = math.degrees(roll)
        rospy.loginfo(f"External Pos - LAT: {lat}, LON: {lon}, ALT: {alt}, HEADING: {heading_deg}, PITCH: {msg.pitch}, ROLL: {msg.roll}")
        self.external_pub.publish(msg)
    # ------------------ Helper Functions ------------------ #
    def is_ready_to_arm(self):
        if not self.current_state.connected:
            rospy.logwarn_throttle(5, "Waiting for FCU connection...")
            return False

        if not self.ref_set:
            rospy.logwarn_throttle(5, "Waiting for GPS reference origin and AMSL altitude...")
            return False

        # Skip GPS check for HIL
        # if not rospy.get_param("/use_hil_gps", False):
        #     if hasattr(self.current_gps, 'status') and self.current_gps.status.status < 2:
        #         rospy.logwarn_throttle(5, "Waiting for a 3D GPS fix...")
        #         return False

        if self.current_imu is None:
            rospy.logwarn_throttle(5, "Waiting for IMU data / estimator...")
            return False

        return True



    def send_vtol_transition(self, state: int):
        """Send a VTOL transition request (MC <-> FW)."""
        try:
            req = CommandVtolTransitionRequest()
            req.state = state
            resp = self.vtol_transition_client(req)
            if resp.success:
                rospy.loginfo(f"VTOL transition request accepted (state={state}).")
            else:
                rospy.logwarn(f"VTOL transition request rejected. Result code: {resp.result}")
            return resp.success
        except rospy.ServiceException as e:
            rospy.logerr(f"VTOL transition service call failed: {e}")
            return False


    # ------------------ Main Loop ------------------ #
    def run(self):
            rospy.loginfo("Waiting for vehicle to be ready to arm...")
            while not rospy.is_shutdown() and not self.is_ready_to_arm():
                self.rate.sleep()
            '''
            rospy.loginfo("Vehicle ready. Waiting for first waypoint before takeoff...")
            while not rospy.is_shutdown() and not self.first_waypoint_received:
                rospy.logwarn_throttle(10, "Still waiting for first waypoint...")
                self.rate.sleep()
            rospy.loginfo("First waypoint received. Starting takeoff.")
            '''
            # --- NEW: Hardcode the waypoints here ---
            rospy.loginfo("Using hardcoded waypoints for transition test.")
            '''
            hardcoded_waypoints = [
                (33.87744, -84.33168, 1350.0), (33.87845, -84.35251, 1350.0),
                (33.87946, -84.37334, 1350.0), (33.88047, -84.39417, 1350.0),
                (33.88148, -84.41500, 1350.0),
            ]
            
            hardcoded_waypoints = [
                (33.876, -84.297, self.ref_alt + 50.0),  # 1. First WP, approx. 450m East (within the limit)
                (33.876, -84.288, self.ref_alt + 50.0),  # 2. Second WP, approx. 1.2km East
                (33.876, -84.280, self.ref_alt + 50.0),  # 3. Third WP, approx. 1.9km East
            ]
            for wp in hardcoded_waypoints:
                self.target_pose_buffer.append(wp)
            self.first_waypoint_received = True
            '''
            # --- NEW: Pre-flight Setpoint Streaming ---
            rospy.loginfo("Streaming setpoints for 5 seconds before entering OFFBOARD mode...")
            # We'll send the drone's current position as the initial setpoint
            initial_pose = PoseStamped()
            initial_pose.header.frame_id = "map"
            
            # At 20Hz, 100 iterations is 5 seconds
            for i in range(100):
                if rospy.is_shutdown():
                    break
                initial_pose.header.stamp = rospy.Time.now()
                self.setpoint_pub.publish(initial_pose)
                self.rate.sleep()
            
            rospy.loginfo("Setpoint streaming complete. Starting main control loop.")
            # --- End of New Code ---
            
            takeoff_height = CRUISE_ALT_AMSL - self.ref_amsl   # local ENU z of 1220 m AMSL
            rospy.loginfo(f"Takeoff/cruise: {CRUISE_ALT_AMSL:.0f} m AMSL = {takeoff_height:.0f} m above the origin")
            takeoff_pose = PoseStamped()
            takeoff_pose.header.frame_id = "map"
            takeoff_pose.pose.position.x = 0
            takeoff_pose.pose.position.y = 0
            takeoff_pose.pose.position.z = takeoff_height
            self.target_pose = takeoff_pose
            
            self.flight_phase = "TAKEOFF"


            while not rospy.is_shutdown():
                now = rospy.Time.now()

                # --- Mode and Arming Logic: only until the touchdown is handed to AUTO.LAND ---
                # (before: OFFBOARD was re-requested ~5 s after AUTO.LAND -> climb back to the setpoint, and the
                #  vehicle was re-armed after the auto-disarm on the ground)
                landing_handed_over = self.flight_phase in ("LAND", "LANDED")
                if landing_handed_over:
                    pass
                elif self.current_state.mode != "OFFBOARD" and (now - self.last_request > rospy.Duration(5.0)):
                    try:
                        self.set_mode_client(custom_mode='OFFBOARD')
                        rospy.loginfo("OFFBOARD mode enabled")
                    except rospy.ServiceException as e:
                        rospy.logerr(f"Failed to call set_mode: {e}")
                    self.last_request = now
                elif not self.current_state.armed and (now - self.last_request > rospy.Duration(5.0)):
                    try:
                        self.arming_client(True)
                        rospy.loginfo("Vehicle armed")
                    except rospy.ServiceException as e:
                        rospy.logerr(f"Failed to call arming service: {e}")
                    self.last_request = now

                # --- Flight Logic ---
                if self.current_state.armed:
                    current_e, current_n, _ = pm.geodetic2enu(
                        self.current_gps.latitude, self.current_gps.longitude, 0.0,
                        self.ref_lat, self.ref_lon, 0.0
                    )
                    current_u = self.current_alt.amsl - self.ref_amsl   # same vertical reference as the targets
                    rospy.loginfo(f"Current ENU: E={current_e}, N={current_n}, U={current_u}")

                    # 1. TAKEOFF: Climb vertically
                    # 1. TAKEOFF: Climb vertically
                    if self.flight_phase == "TAKEOFF":
                        self.target_pose.pose.position.z = takeoff_height
                        if abs(current_u - takeoff_height) < 2.0:  # Altitude reached
                            rospy.loginfo("Takeoff altitude reached. Preparing for transition.")

                            # Set a forward setpoint (can be negative x for west)
                            forward_distance = 120.0
                            self.target_pose.pose.position.x = current_e - forward_distance  # negative = west
                            self.target_pose.pose.position.y = current_n

                            # Compute yaw toward target
                            target_e = self.target_pose.pose.position.x
                            target_n = self.target_pose.pose.position.y
                            desired_yaw = math.atan2(target_n - current_n, target_e - current_e)
                            self.set_yaw(desired_yaw)

                            # Wait until drone roughly points toward setpoint
                            yaw_error = abs(math.atan2(math.sin(desired_yaw - self.current_yaw), math.cos(desired_yaw - self.current_yaw)))
                            rospy.loginfo(f"Desired yaw: {math.degrees(desired_yaw):.1f}, Current yaw: {math.degrees(self.current_yaw):.1f}, Error: {math.degrees(yaw_error):.1f}")
                            # if yaw_error < math.radians(5):
                            
                            self.flight_phase = "PREPARE_TRANSITION"
                            self.prepare_transition_start_time = rospy.Time.now()


                    # 2. PREPARE_TRANSITION: Hold forward setpoint to gain speed
                    elif self.flight_phase == "PREPARE_TRANSITION":
                        hor_speed, vu = self.get_speeds(current_e, current_n, current_u, now)
                        # vertical speed trend (ΔU / Δt)
                        if vu is not None:
                            self.vspeed_history.append(vu)
                        avg_vv = sum(self.vspeed_history) / len(self.vspeed_history) if self.vspeed_history else 0.0

                        rospy.loginfo_throttle(1, f"Hor speed={hor_speed:.1f} m/s, Vert speed={avg_vv:.1f} m/s")

                        required_speed = 18.0  # FW_AIRSPD_MIN (15) + margin

                        max_prepare_time = rospy.Duration(25.0)  # timeout safety
                        time_in_prepare = now - self.prepare_transition_start_time

                        if (hor_speed >= required_speed and avg_vv > -0.5) or (time_in_prepare > max_prepare_time):
                            rospy.loginfo("Criteria met (or timeout). Sending FW transition request.")
                            try:
                                resp = self.vtol_transition_client(state=CommandVtolTransitionRequest.STATE_FW)
                                rospy.loginfo(f"Transition response: success={resp.success}, result={resp.result}")
                            except rospy.ServiceException as e:
                                rospy.logerr(f"VTOL transition service failed: {e}")
                            self.flight_phase = "TRANSITIONING"
                            self.transition_request_time = now
                        else:
                            # keep holding forward setpoint until criteria met
                            pass


                    # --- TRANSITIONING phase ---
                    elif self.flight_phase == "TRANSITIONING":
                        if self.extended_state.vtol_state == ExtendedState.VTOL_STATE_FW:
                            rospy.loginfo("Transition to fixed-wing successful!")
                            self.flight_phase = "MISSION"
                    
                    # --- MISSION phase ---
                    elif self.flight_phase == "MISSION":
                        with self.buf_lock:
                            # 1) right after the transition: the mission; switch to the passed waypoints as soon as
                            #    AgentFly has passed a waypoint that is not on the mission (the MPC's Interim_ points)
                            if self.using_mission and any(w[3] not in self.mission_names for w in self.target_pose_buffer):
                                self.switch_to_queue("AgentFly passed a non-mission waypoint")
                            buf = self.mission_buf if self.using_mission else self.target_pose_buffer
                            # slide: drop points already reached or passed (keep the last one)
                            while len(buf) > 1 and self.wp_reached(buf, current_e, current_n):
                                buf.popleft()
                            head = buf[0] if buf else None
                            src = "mission" if self.using_mission else "passed"
                        if head is not None:
                            # setpoint = current waypoint (PX4 FW guidance flies to it at trim airspeed)
                            lat, lon, alt = head[:3]
                            target_e, target_n, target_u = self.wp_to_enu(lat, lon, alt)
                            dist = math.hypot(target_e - current_e, target_n - current_n)
                            rospy.loginfo_throttle(2, f"Distance to {head[3] or 'waypoint'}: {dist:.1f} m ({src}; "
                                                      f"{len(buf)} left, {len(self.target_pose_buffer)} queued)")
                            self.target_pose.pose.position.x = target_e
                            self.target_pose.pose.position.y = target_n
                            self.target_pose.pose.position.z = target_u   # waypoint altitude (1220 m AMSL -> local)

                            # Waypoint reached: move to the next queued one. The last point stays the setpoint (PX4
                            # circles it) until AgentFly passes the next one. Landing only when nothing new came for
                            # LAND_AFTER_IDLE_S (the stream has ended).
                            done = False
                            if dist < WP_RADIUS_M and src == "mission":
                                with self.buf_lock:
                                    if len(buf) > 1 and buf[0] == head:
                                        buf.popleft()
                                    elif len(buf) <= 1:             # end of the mission: continue with the queue
                                        self.switch_to_queue("end of the mission reached")
                            elif dist < WP_RADIUS_M:
                                with self.buf_lock:
                                    if len(self.target_pose_buffer) > 1 and self.target_pose_buffer[0] == head:
                                        self.target_pose_buffer.popleft()
                                    last_left = len(self.target_pose_buffer) <= 1
                                idle = (self.last_passed_time is None or
                                        (now - self.last_passed_time).to_sec() > LAND_AFTER_IDLE_S)
                                done = last_left and idle
                                if done:
                                    with self.buf_lock:
                                        self.target_pose_buffer.clear()
                                if done:
                                    rospy.loginfo("Final waypoint reached: starting the landing path (FW -> MC).")
                                    self.start_landing(current_e, current_n, target_u)

                        else:
                            rospy.loginfo_throttle(1, "No waypoints. Waiting for mission data...")

                    # --- LANDING 1: APPROACH (FW) - straight run-up to the back-transition distance ---
                    elif self.flight_phase == "APPROACH":
                        L = self.land
                        self.set_landing_setpoint(L["le"], L["ln"])
                        v, _ = self.ground_velocity()
                        d = math.hypot(L["le"] - current_e, L["ln"] - current_n)
                        rospy.loginfo_throttle(1, f"APPROACH: {d:.0f} m to landing point, back-transition at "
                                                  f"{self.stop_distance(v):.0f} m ({v:.1f} m/s)")
                        if d <= self.stop_distance(v):
                            rospy.loginfo("Back-transition requested (FW -> MC).")
                            self.send_vtol_transition(CommandVtolTransitionRequest.STATE_MC)
                            L["bt_req"] = now
                            self.flight_phase = "BACK_TRANSITION"

                    # --- LANDING 2: BACK_TRANSITION - setpoint stays on the landing point, decelerating on the line ---
                    elif self.flight_phase == "BACK_TRANSITION":
                        L = self.land
                        self.set_landing_setpoint(L["le"], L["ln"])
                        if self.extended_state.vtol_state == ExtendedState.VTOL_STATE_MC:
                            v, _ = self.ground_velocity()
                            # carrot starts at the aircraft's position projected on the line, at its current speed
                            proj = (current_e - L["e0"]) * L["ue"] + (current_n - L["n0"]) * L["un"]
                            L["s_c"], L["v_c"], L["t_prev"] = min(max(proj, 0.0), L["total"]), v, now
                            rospy.loginfo(f"MC mode reached at {v:.1f} m/s, "
                                          f"{L['total'] - L['s_c']:.0f} m before the landing point: decelerating.")
                            self.flight_phase = "DECEL"
                        elif (now - L["bt_req"]).to_sec() > BT_TIMEOUT_S:
                            rospy.logwarn("Not in MC yet: back-transition request re-sent.")
                            self.send_vtol_transition(CommandVtolTransitionRequest.STATE_MC)
                            L["bt_req"] = now

                    # --- LANDING 3: DECEL (MC) - carrot slides along the line, speed sqrt(2 a d) -> 0 at the point ---
                    elif self.flight_phase == "DECEL":
                        L = self.land
                        dt = max((now - L["t_prev"]).to_sec(), 0.0)
                        L["t_prev"] = now
                        d_left = max(L["total"] - L["s_c"], 0.0)
                        L["v_c"] = min(max(L["v_c"], V_CARROT_MIN), math.sqrt(2.0 * DECEL_A * d_left))
                        L["s_c"] = min(L["s_c"] + L["v_c"] * dt, L["total"])
                        proj = (current_e - L["e0"]) * L["ue"] + (current_n - L["n0"]) * L["un"]
                        L["s_c"] = min(max(L["s_c"], proj), L["total"])     # never pull the aircraft backwards
                        self.set_landing_setpoint(L["e0"] + L["ue"] * L["s_c"], L["n0"] + L["un"] * L["s_c"])
                        rospy.loginfo_throttle(1, f"DECEL: carrot {L['total'] - L['s_c']:.0f} m before the landing "
                                                  f"point, carrot speed {L['v_c']:.1f} m/s")
                        if L["s_c"] >= L["total"] - 0.5:
                            L["hover_start"] = now
                            self.flight_phase = "HOVER"

                    # --- LANDING 4: HOVER over the landing point, then AUTO.LAND ---
                    elif self.flight_phase == "HOVER":
                        L = self.land
                        self.set_landing_setpoint(L["le"], L["ln"])
                        v, _ = self.ground_velocity()
                        d = math.hypot(L["le"] - current_e, L["ln"] - current_n)
                        if d < HOVER_TOL_M and v < HOVER_SPEED_MS:
                            L["hover_ok_since"] = L["hover_ok_since"] or now
                        else:
                            L["hover_ok_since"] = None
                        settled = L["hover_ok_since"] is not None and \
                            (now - L["hover_ok_since"]).to_sec() >= HOVER_HOLD_S
                        too_long = (now - L["hover_start"]).to_sec() > HOVER_MAX_S
                        rospy.loginfo_throttle(1, f"HOVER: {d:.1f} m from the landing point, {v:.1f} m/s")
                        if settled or too_long:
                            if too_long and not settled:
                                rospy.logwarn("Hover not settled within the time limit: descending anyway.")
                            L["z_c"], L["t_prev"] = current_u, now        # descent starts from the current height
                            rospy.loginfo(f"Descending in OFFBOARD from {current_u:.0f} m to {DESCEND_TO_M:.0f} m "
                                          f"at up to {DESCENT_RATE:.1f} m/s.")
                            self.flight_phase = "DESCEND"

                    # --- LANDING 5: DESCEND (MC, OFFBOARD) - altitude setpoint ramps down over the landing point ---
                    elif self.flight_phase == "DESCEND":
                        L = self.land
                        dt = max((now - L["t_prev"]).to_sec(), 0.0)
                        L["t_prev"] = now
                        L["z_c"] = max(L["z_c"] - DESCENT_RATE * dt, DESCEND_TO_M)
                        L["z_c"] = max(L["z_c"], current_u - 20.0)    # setpoint at most 20 m below the vehicle
                        self.set_landing_setpoint(L["le"], L["ln"], L["z_c"])
                        rospy.loginfo_throttle(2, f"DESCEND: {current_u:.0f} m, setpoint {L['z_c']:.0f} m")
                        if current_u <= DESCEND_TO_M + 2.0:
                            rospy.loginfo("Low altitude reached: AUTO.LAND for the touchdown.")
                            self.request_auto_land(now)
                            self.flight_phase = "LAND"

                    # --- LANDING 6: LAND (AUTO.LAND) - PX4 lands and disarms; re-request if the mode did not change ---
                    elif self.flight_phase == "LAND":
                        if self.extended_state.landed_state == ExtendedState.LANDED_STATE_ON_GROUND:
                            rospy.loginfo("Landed (on ground).")
                            self.flight_phase = "LANDED"
                        elif self.current_state.mode != "AUTO.LAND" and \
                                (now - self.land["land_req"]).to_sec() > LAND_RETRY_S:
                            rospy.logwarn(f"Mode is {self.current_state.mode}, not AUTO.LAND: request re-sent.")
                            self.request_auto_land(now)


                # Publish the target pose on every loop (not after the landing is handed to AUTO.LAND)
                if self.flight_phase not in ("LAND", "LANDED"):
                    self.target_pose.header.stamp = rospy.Time.now()
                    self.setpoint_pub.publish(self.target_pose)
                self.rate.sleep()




if __name__ == '__main__':
    try:
        controller = VtolController()
        controller.run()
    except rospy.ROSInterruptException:
        pass