cmake_minimum_required(VERSION 2.8.3)
project(BT_ROS_Node)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  message_generation
  actionlib
  actionlib_msgs
  behaviortree_cpp_v3
  #af_to_ros_middleware
)


## Generate messages in the 'msg' folder
add_message_files(
   FILES
   bid.msg
   auction.msg
   contract.msg
   AircraftConflict.msg
   WaypointPassed.msg
   Waypoint.msg
   ChangeFlightPlan.msg
   waypointData.msg
   waypointDataArray.msg
   trajectInitiate.msg
   trajectInitiate1.msg
   trajectreturn.msg  # Add the missing message file here
 )

add_action_files(
  DIRECTORY action
  FILES   
  findreturnwaypoint.action 
  findnextwaypoint.action 
  TurnLeft_LOC_I.action 
  trajectorygen1.action
)

generate_messages(
   DEPENDENCIES
   std_msgs  geometry_msgs actionlib_msgs
)


catkin_package(

CATKIN_DEPENDS message_runtime actionlib_msgs  geometry_msgs
)


include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)



add_executable(PSU  src/PSU.cpp)
target_link_libraries(PSU ${catkin_LIBRARIES})

add_executable(findreturnwaypoint src/findreturnwaypoint.cpp)
target_link_libraries(findreturnwaypoint ${catkin_LIBRARIES})
add_dependencies(findreturnwaypoint ${BT_ROS_Node_EXPORTED_TARGETS})

add_executable(findnextwaypoint src/findnextwaypoint.cpp)
target_link_libraries(findnextwaypoint ${catkin_LIBRARIES})
add_dependencies(findnextwaypoint ${BT_ROS_Node_EXPORTED_TARGETS})


add_executable(TurnLeft_LOC_I src/TurnLeft_LOC_I.cpp)
target_link_libraries(TurnLeft_LOC_I ${catkin_LIBRARIES})
add_dependencies(TurnLeft_LOC_I ${BT_ROS_Node_EXPORTED_TARGETS})


add_executable(trajectorygen1 src/trajectorygen1.cpp)
target_link_libraries(trajectorygen1 ${catkin_LIBRARIES})
add_dependencies(trajectorygen1 ${BT_ROS_Node_EXPORTED_TARGETS})


add_executable(agent1 src/agent1.cpp src/dummy_nodes_ros.cpp)
target_link_libraries(agent1 ${BEHAVIOR_TREE_LIBRARY} ${catkin_LIBRARIES})

add_executable(agent2 src/agent2.cpp src/dummy_nodes_ros.cpp)
target_link_libraries(agent2 ${BEHAVIOR_TREE_LIBRARY} ${catkin_LIBRARIES})

add_dependencies(agent1 ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
add_dependencies(agent2 ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_library(misc_lib INTERFACE)
target_include_directories(misc_lib INTERFACE include/tBT_ROS_Node/misc.h)






