#!/usr/bin/env python3
import rospy
import pymap3d as pm
import math
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
import tf.transformations
from mavros_msgs.msg import State, ExtendedState
from sensor_msgs.msg import Imu, NavSatFix
from tf.transformations import euler_from_quaternion
from mavros_msgs.srv import CommandBool, SetMode, CommandVtolTransition
from mavros_msgs.srv import CommandVtolTransition, CommandVtolTransitionRequest
from af_to_ros_middleware.msg import UpdateExternalAircraftPosition, WaypointPassed
from collections import deque
from std_msgs.msg import String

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

        # Subscribers
        rospy.Subscriber('mavros/state', State, self.state_cb)
        rospy.Subscriber('mavros/extended_state', ExtendedState, self.extended_state_cb)
        rospy.Subscriber('/wp_passed', WaypointPassed, self.waypoint_update_cb)
        rospy.Subscriber('/mavros/global_position/global', NavSatFix, self.gps_cb)
        rospy.Subscriber('/mavros/imu/data', Imu, self.imu_cb)
        rospy.Subscriber('/start_track', String, self.start_tracking_cb)
        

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
        self.ref_lat = float(msg.latitude)
        self.ref_lon = float(msg.longitude)
        self.ref_alt = float(msg.altitude)
        self.ref_set = True
        rospy.loginfo(f"Using PX4 GPS/Home as ENU origin: LAT {self.ref_lat}, LON {self.ref_lon}, ALT {self.ref_alt}")

    def imu_cb(self, msg):
        self.current_imu = msg
    def get_horizontal_speed(self, e, n, now):
        """Compute horizontal speed from ENU positions."""
        hor_speed = 0.0
        if self.prev_en is not None and self.prev_time is not None:
            dt = (now - self.prev_time).to_sec()
            if dt > 0:
                de = e - self.prev_en[0]
                dn = n - self.prev_en[1]
                hor_speed = (de**2 + dn**2)**0.5 / dt
        self.prev_en = (e, n)
        self.prev_time = now
        return hor_speed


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
            rospy.loginfo("New trajectory plan received. Ready to update waypoints.")
    def waypoint_update_cb(self, msg):
        # Ignore messages for other aircraft
        if msg.id != self.aircraft_id:
            return

        # Ignore further updates after first batch unless New trajectory plan received
        if getattr(self, 'waypoints_received', False) and not self.new_trajectory:
            return

        try:
            remaining_wps = getattr(msg, 'remaining', None)
            if not remaining_wps:
                rospy.logwarn(f"No valid waypoints for {self.aircraft_id}.")
                return

            # Only accept if there are more than 10 waypoints
            if len(remaining_wps) <= 10:
                rospy.logwarn(f"Waypoint message ignored: only {len(remaining_wps)} waypoints received.")
                return

            self.target_pose_buffer.clear()

            # Append all new waypoints
            for wp in remaining_wps:
                lat, lon, alt = None, None, None
                if hasattr(wp, 'lat') and wp.lat is not None: lat = float(wp.lat)
                if hasattr(wp, 'lon') and wp.lon is not None: lon = float(wp.lon)
                if hasattr(wp, 'alt') and wp.alt is not None: alt = float(wp.alt)
                if lat and abs(lat) > 1e6: lat /= 1e7
                if lon and abs(lon) > 1e6: lon /= 1e7
                if lat is None or lon is None: continue
                if alt is None: alt = getattr(self, 'ref_alt', 0.0) + 50.0
                self.target_pose_buffer.append((lat, lon, alt))

            # Mark that waypoints have been received
            self.waypoints_received = True
            self.new_trajectory = False 
            rospy.loginfo(f"Received {len(self.target_pose_buffer)} waypoints for {self.aircraft_id}")

        except Exception as e:
            rospy.logerr(f"Error processing waypoints: {e}")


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
        
        heading_deg = math.degrees(yaw)
        if heading_deg < 0:
            heading_deg += 360.0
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
            rospy.logwarn_throttle(5, "Waiting for GPS reference origin...")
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
            
            takeoff_altitude_amsl = 1350.0  # Example: 1350m above sea level
            takeoff_pose = PoseStamped()
            takeoff_pose.header.frame_id = "map"
            takeoff_pose.pose.position.x = 0
            takeoff_pose.pose.position.y = 0
            takeoff_pose.pose.position.z = takeoff_altitude_amsl
            self.target_pose = takeoff_pose
            
            self.flight_phase = "TAKEOFF"


            while not rospy.is_shutdown():
                now = rospy.Time.now()

                # --- Mode and Arming Logic (Unchanged) ---
                if self.current_state.mode != "OFFBOARD" and (now - self.last_request > rospy.Duration(5.0)):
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
                    current_e, current_n, current_u = pm.geodetic2enu(
                        self.current_gps.latitude, self.current_gps.longitude, self.current_gps.altitude,
                        self.ref_lat, self.ref_lon, self.ref_alt
                    )
                    rospy.loginfo(f"Current ENU: E={current_e}, N={current_n}, U={current_u}")

                    # 1. TAKEOFF: Climb vertically
                    # 1. TAKEOFF: Climb vertically
                    if self.flight_phase == "TAKEOFF":
                        self.target_pose.pose.position.z = takeoff_altitude_amsl
                        if abs(current_u - takeoff_altitude_amsl) < 2.0:  # Altitude reached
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
                            yaw_error = abs(desired_yaw - self.current_yaw)
                            rospy.loginfo(f"Desired yaw: {math.degrees(desired_yaw):.1f}, Current yaw: {math.degrees(self.current_yaw):.1f}, Error: {math.degrees(yaw_error):.1f}")
                            # if yaw_error < math.radians(5):
                            
                            self.flight_phase = "PREPARE_TRANSITION"
                            self.prepare_transition_start_time = rospy.Time.now()


                    # 2. PREPARE_TRANSITION: Hold forward setpoint to gain speed
                    elif self.flight_phase == "PREPARE_TRANSITION":
                        hor_speed = self.get_horizontal_speed(current_e, current_n, now)
                        # compute vertical speed trend (ΔU / Δt)
                        if self.prev_time is not None:
                            dt = (now - self.prev_time).to_sec()
                            if dt > 0:
                                vu = (current_u - self.prev_en[2]) / dt if self.prev_en and len(self.prev_en) == 3 else 0.0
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
                        if self.target_pose_buffer:
                            # Compute vector to current waypoint
                            lat, lon, alt = self.target_pose_buffer[0]
                            target_e, target_n, target_u = pm.geodetic2enu(lat, lon, alt,
                                                                            self.ref_lat, self.ref_lon, self.ref_alt)
                            dx = target_e - current_e
                            dy = target_n - current_n
                            dz = target_u - current_u
                            dist = math.hypot(dx, dy)
                            rospy.loginfo_throttle(2, f"Distance to waypoint: {dist:.1f} m")

                            # Dynamic step size
                            max_step = 100.0  # meters per cycle, tune as needed
                            step_size = min(max_step, dist)
                            scale = step_size / dist if dist > 0 else 0.0

                            # Interpolated target
                            interp_e = current_e + dx 
                            interp_n = current_n + dy 
                            interp_u = current_u + dz
                            self.target_pose.pose.position.x = interp_e
                            self.target_pose.pose.position.y = interp_n
                            self.target_pose.pose.position.z = 1350.0  # Maintain cruise altitude

                            # Update yaw toward motion vector
                            #desired_yaw = math.atan2(dy, dx)
                            #self.set_yaw(desired_yaw)

                            # Check if waypoint reached (acceptance radius)
                            wp_radius = 100.0
                            # inside your final-waypoint handling block
                            if dist < wp_radius:
                                self.target_pose_buffer.popleft()
                                if not self.target_pose_buffer:
                                    rospy.loginfo("Final waypoint reached. Transitioning back to MC for landing.")

                                    # Ensure we keep publishing current setpoints at 20 Hz to keep OFFBOARD alive while switching
                                    publish_deadline = rospy.Time.now() + rospy.Duration(2.0)
                                    t0 = rospy.Time.now()
                                    while rospy.Time.now() < publish_deadline and not rospy.is_shutdown():
                                        # republish the current target_pose to avoid offboard timeout
                                        self.target_pose.header.stamp = rospy.Time.now()
                                        self.setpoint_pub.publish(self.target_pose)
                                        self.rate.sleep()

                                    # 1) request VTOL -> MC transition (if you're VTOL)
                                    try:
                                        self.send_vtol_transition(CommandVtolTransitionRequest.STATE_MC)
                                        rospy.loginfo("Requested VTOL->MC transition for landing.")
                                    except rospy.ServiceException as e:
                                        rospy.logerr(f"VTOL transition service failed: {e}")

                                    # Wait until autopilot reports MC mode/VTOL state changed (optional)
                                    wait_start = rospy.Time.now()
                                    wait_timeout = rospy.Duration(5.0)
                                    while (rospy.Time.now() - wait_start) < wait_timeout and not rospy.is_shutdown():
                                        # check extended_state or current_state to confirm
                                        if getattr(self, "current_state", None) and self.current_state.mode == "AUTO.MISSION":
                                            # some setups go directly to AUTO.MISSION; this is optional
                                            break
                                        if getattr(self, "extended_state", None) and \
                                        getattr(self.extended_state, "vtol_state", None) == ExtendedState.VTOL_STATE_MC:
                                            break
                                        # keep publishing until transition completes
                                        self.target_pose.header.stamp = rospy.Time.now()
                                        self.setpoint_pub.publish(self.target_pose)
                                        self.rate.sleep()

                                    # 2) set PX4 to AUTO.LAND (multicopter land mode)
                                    try:
                                        resp = self.set_mode_client(custom_mode='AUTO.LAND')
                                        rospy.loginfo(f"Set mode request for AUTO.LAND sent. Response: {resp}")
                                    except rospy.ServiceException as e:
                                        rospy.logerr(f"Failed to set mode to AUTO.LAND: {e}")

                                    # enter a LAND phase in your state machine so other logic doesn't interfere
                                    self.flight_phase = "LAND"


                        else:
                            rospy.loginfo_throttle(1, "No waypoints. Waiting for mission data...")


                # Publish the target pose on every loop
                self.target_pose.header.stamp = rospy.Time.now()
                self.setpoint_pub.publish(self.target_pose)
                self.rate.sleep()




if __name__ == '__main__':
    try:
        controller = VtolController()
        controller.run()
    except rospy.ROSInterruptException:
        pass
