#cmake_minimum_required(VERSION 3.0.2)
cmake_minimum_required(VERSION 3.15)

project(trajectoryplanner)

set(CMAKE_CXX_STANDARD 17)
#set(xlnt_DIR "/home/negasa/vcpkg/packages/xlnt_x64-linux/share/xlnt")
# set(xlnt_DIR "/home/negasa/xlnt/lib/cmake/xlnt")
# find_package(xlnt REQUIRED)
set(CASADI_DIR "/home/negasa/casadi_install")
find_package(catkin REQUIRED COMPONENTS
    geometry_msgs
    roscpp
    rospy
    std_msgs
    message_generation
    message_runtime
    tf2
    af_to_ros_middleware
    trajectory_prediction
    )
find_package(casadi REQUIRED)
add_message_files(DIRECTORY msg
    FILES
    FILES
   waypointData.msg
   waypointDataArray.msg
   trajectInitiate.msg
   trajectInitiate1.msg
   trajectreturn.msg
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
target_include_directories(misc_lib INTERFACE include/trajectoryplanner/misc.h)
add_library(libxl_lib INTERFACE)
# target_include_directories(libxl_lib INTERFACE include/libxl-4.2.0/include_cpp/libxl.h)

# include_directories(/home/negasa/Downloads/libxl-lin-4.2.0/libxl-4.2.0/include_cpp)


#target_link_libraries(trajectoryplanner ${catkin_LIBRARIES})
#add_dependencies(trajectoryplanner ${catkin_EXPORTED_TARGETS})

add_executable(optimal_node src/optimal_node.cpp)
target_compile_features(optimal_node PRIVATE cxx_std_17)
target_compile_options(optimal_node PRIVATE -O3)
target_include_directories(optimal_node BEFORE PRIVATE ${CASADI_DIR}/include)
target_include_directories(optimal_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(optimal_node ${catkin_LIBRARIES} ${CASADI_DIR}/lib/libcasadi.so)
set_target_properties(optimal_node PROPERTIES BUILD_RPATH "${CASADI_DIR}/lib" INSTALL_RPATH "${CASADI_DIR}/lib")
add_dependencies(optimal_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})



FOREACH (target ${BUILD_TARGETS})
    target_link_libraries(${target} ${catkin_LIBRARIES} misc_lib)
    add_dependencies(${target} ${PROJECT_NAME}_generate_messages_cpp)
ENDFOREACH ()