cmake_minimum_required(VERSION 3.0.2)
project(trajectory_prediction)

#cmake_minimum_required(VERSION 3.0.2)
#cmake_minimum_required(VERSION 3.15)


find_package(catkin REQUIRED COMPONENTS
    geometry_msgs
    roscpp
    rospy
    std_msgs
    message_generation
    message_runtime
    tf2
    af_to_ros_middleware
    )
add_message_files(DIRECTORY msg
   FILES
   PredictedTrajectory.msg
   PredictedState.msg

  )
   
generate_messages(
    DEPENDENCIES std_msgs geometry_msgs
)
catkin_package(CATKIN_DEPENDS roscpp std_msgs geometry_msgs message_runtime)
include_directories(external/csv-parser/include)

include_directories(
    include
    ${catkin_INCLUDE_DIRS}
)

add_library(misc_lib INTERFACE)
target_include_directories(misc_lib INTERFACE include/trajectory_prediction/misc.h)
add_library(libxl_lib INTERFACE)


#target_link_libraries(trajectoryplanner ${catkin_LIBRARIES})
#add_dependencies(trajectoryplanner ${catkin_EXPORTED_TARGETS})


FOREACH (target ${BUILD_TARGETS})
    target_link_libraries(${target} ${catkin_LIBRARIES} misc_lib)
    add_dependencies(${target} ${PROJECT_NAME}_generate_messages_cpp)
ENDFOREACH ()
