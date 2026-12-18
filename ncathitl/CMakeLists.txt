cmake_minimum_required(VERSION 3.0.2)
project(ncathitl)

## Compile as C++11, supported in ROS Kinetic and newer
set(CMAKE_CXX_STANDARD 17)


## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  mavros_msgs
  roscpp
  rospy
  std_msgs
  geometry_msgs
  message_generation
  message_runtime
  tf2
  af_to_ros_middleware
  trajectoryplanner
)

generate_messages(DEPENDENCIES std_msgs geometry_msgs mavros_msgs)
catkin_package(CATKIN_DEPENDS roscpp std_msgs mavros_msgs geometry_msgs message_runtime)

add_executable(vtol_controller_node src/vtol_controller_node.cpp)
target_compile_features(vtol_controller_node PRIVATE cxx_std_17)
target_link_libraries(vtol_controller_node ${catkin_LIBRARIES})
add_dependencies(vtol_controller_node ${catkin_EXPORTED_TARGETS})

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
)

add_library(misc_lib INTERFACE)
target_include_directories(misc_lib INTERFACE include/ncathitl/misc.h)
FOREACH (target ${BUILD_TARGETS})
    target_link_libraries(${target} ${catkin_LIBRARIES} misc_lib)
    add_dependencies(${target} ${PROJECT_NAME}_generate_messages_cpp)
ENDFOREACH ()
