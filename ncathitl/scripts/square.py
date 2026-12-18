#!/usr/bin/env python3

# ROS python API
import rospy
# 3D point & Stamped Pose msgs
from geometry_msgs.msg import Point, PoseStamped,  Quaternion
# import all mavros messages and services
from mavros_msgs.msg import *
from mavros_msgs.srv import *
import math
import numpy as np
import utm
from tf.transformations import quaternion_from_euler
from time import sleep
from af_to_ros_middleware.msg import AircraftStates
from af_to_ros_middleware.msg import AircraftState
from trajectoryplanner.msg import waypointData, waypointDataArray
from af_to_ros_middleware.msg import Waypoint
# Modes are activated using ROS services

def setArm():
    rospy.wait_for_service('mavros/cmd/arming')
    try:
        armService = rospy.ServiceProxy('mavros/cmd/arming', mavros_msgs.srv.CommandBool)
        armService(True)
    except rospy.ServiceException:
        print ("Service arming call failed: %s"%e)

def setDisarm():
    rospy.wait_for_service('mavros/cmd/arming')
    try:
        armService = rospy.ServiceProxy('mavros/cmd/arming', mavros_msgs.srv.CommandBool)
        armService(False)
    except rospy.ServiceException:
        print ("Service disarming call failed: %s"%e)

def setOffboardMode():
    rospy.wait_for_service('mavros/set_mode')
    try:
        flightModeService = rospy.ServiceProxy('mavros/set_mode', mavros_msgs.srv.SetMode)
        flightModeService(custom_mode='OFFBOARD')
    except rospy.ServiceException:
        print ("service set_mode call failed: %s. Offboard Mode could not be set."%e)


class Controller:
    # Initialization method
    def __init__(self):
        self.state               = State() # rraaa state
        self.sp                  = PoseStamped() # Instantiate a setpoint message
        yaw_degrees              = 0  # North
        yaw                      = math.radians(yaw_degrees)
        quaternion               = quaternion_from_euler(0, 0, yaw)
# Current GPS coordinates (latitude and longitude)
        self.current_latitude = 33.752600
        self.current_longitude = -84.379560
  
# Target GPS coordinates (latitude and longitude)
        self.target_latitude = []
        self.target_longitude = []
        #target_utm_coords=[]
        self.x=[]
        self.y=[]
        self.current_utm_coords=0
        self.target_utm_coords=[]
        self.waypointsx = [0.0] * 31
        self.waypointsy = [0.0] * 31
# Convert GPS coordinates to local Cartesian coordinates (meters)
        print(self.target_latitude,self.target_longitude)
        #for i in range(38):
        
        z = 500.0  # Set your desired altitude here (in meters)
            #print(self.target_utm_coords)
        self.sp.pose.orientation = Quaternion(*quaternion)       
        self.local_pos           = Point(0.0, 0.0, 0.0) # Local position of the rraaa
        self.counter             = 0 # Counter to keep the number of waypoints reached
        self.waypointsx          = self.x # Waypoints
        self.waypointsy          = self.y # Waypoints
 
    
    ##### Callbacks #####


    ## Local position callback
    def posCb(self, msg):
        self.local_pos.x = msg.pose.position.x
        self.local_pos.y = msg.pose.position.y
        self.local_pos.z = msg.pose.position.z


    ## rraaa State callback
    def stateCb(self, msg):
        self.state = msg
        
    def CbfromAgentFly(self, msg):
        for i in range(30):
            # self.target_latitude.append(msg.waypoints[0].lat[i])
            # self.target_longitude.append(msg.waypoints[0].lon[i])
            self.current_utm_coords=utm.from_latlon(self.current_latitude,self.current_longitude)
            self.target_utm_coords=utm.from_latlon(msg.waypoints[0].lat[i],msg.waypoints[0].lon[i])
        #target_utm_coords=utm.from_latlon(self.target_latitude[0], self.target_longitude[0])
            self.x.append(self.target_utm_coords[0] - self.current_utm_coords[0])
            self.y.append(self.target_utm_coords[1] - self.current_utm_coords[1])
            print(self.x,self.y)
		
    ## Update setpoint message
    # def updateSp(self):

    #     self.sp.pose.position.x = self.waypointsx[self.counter]
    #     self.sp.pose.position.y = self.waypointsy[self.counter]
    #     if (abs(self.local_pos.x-self.sp.pose.position.x)<150 and abs(self.local_pos.y-self.sp.pose.position.y)<150):
    #     # Once waypoint reached within 1.5m, counter is increased and we change to next waypoint
    #         self.counter=self.counter+1
    #         print (self.counter)
    def updateSp(self):
        if self.counter < len(self.waypointsx):
            self.sp.pose.position.x = self.waypointsx[self.counter]
            self.sp.pose.position.y = self.waypointsy[self.counter]
            if (abs(self.local_pos.x - self.sp.pose.position.x) < 1.5 and abs(self.local_pos.y - self.sp.pose.position.y) < 1.5):
                self.counter += 1
                print(self.counter)
        # else:
        #     # Stop publishing new setpoints if all waypoints are reached
        #     self.sp.pose.position.x = self.waypointsx[-1]
        #     self.sp.pose.position.y = self.waypointsy[-1]


# Main function
def main():

    # Initiate node
    rospy.init_node('rraaa_node', anonymous=True)

    # rraaa object
    rraaa = Controller()

    # ROS loop rate, [Hz]
    rate = rospy.Rate(100.0)

    # Subscribe to state
    rospy.Subscriber('mavros/state', State, rraaa.stateCb)
    rospy.Subscriber('/optimaldata', waypointDataArray, rraaa.CbfromAgentFly)
    # Subscribe to local position
    rospy.Subscriber('mavros/local_position/pose', PoseStamped, rraaa.posCb)

    #############################################
    ### MISSING ###
    # Add the right topic name for the publisher
    #     
    # Setpoint publisher
    sp_pub = rospy.Publisher('/mavros/setpoint_position/local', PoseStamped, queue_size=1)

    ### END MISSING ###

    # Make sure the rraaa is armed
    while not rraaa.state.armed:
        setArm()
        rate.sleep()

    # We need to send few setpoint messages, then activate OFFBOARD mode, to take effect
    k=0
    while k<30:
        sp_pub.publish(rraaa.sp)
        rate.sleep()
        k = k+1

    # Activate OFFBOARD mode
    setOffboardMode()

    # ROS main loop
    while not rospy.is_shutdown():
        if (rraaa.counter < 30):
            rraaa.updateSp()
        else:
            setDisarm()
        sp_pub.publish(rraaa.sp)

        rate.sleep()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
