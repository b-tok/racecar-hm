cmake_minimum_required(VERSION 2.8.3)
project(teleoperation)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  joy
  cv_bridge
  message_generation
)
find_package(OpenCV REQUIRED)

## Declare ROS messages and services
add_message_files(FILES navigation.msg)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(
  #INCLUDE_DIRS include
  #LIBRARIES teleoperation
  #CATKIN_DEPENDS roscpp rospy std_msgs joy sensor_msgs cv_bridge opencv2 message_runtime
  #DEPENDS system_lib
)

include_directories(include/line_detection ${catkin_INCLUDE_DIRS})
include_directories(${OpenCV_INCLUDE_DIRS})

## Controller
add_executable(xbox_controller src/xbox_controller.cpp)
target_link_libraries(xbox_controller ${catkin_LIBRARIES})

add_executable(ps4_controller src/ps4_controller.cpp)
target_link_libraries(ps4_controller ${catkin_LIBRARIES})

## Line following
add_executable(detection src/line_detection/detection.cpp src/line_detection/line_detection.cpp)
target_link_libraries(detection ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(detection teleoperation_generate_messages_cpp)

add_executable(motion src/line_detection/motion_node.cpp)
target_link_libraries(motion ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(motion teleoperation_generate_messages_cpp)

## Switch
add_executable(switch src/switch.cpp)
target_link_libraries(switch ${catkin_LIBRARIES})


