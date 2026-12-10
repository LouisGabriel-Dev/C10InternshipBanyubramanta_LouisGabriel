cmake_minimum_required(VERSION 3.16)
project(auv_mission_bt)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(btcpp_ros2_interfaces REQUIRED)

add_executable(auv_mission_bt src/auv_mission_bt.cpp)
ament_target_dependencies(auv_mission_bt
  rclcpp ament_index_cpp rclcpp_action std_msgs geometry_msgs turtlesim
  behaviortree_cpp behaviortree_ros2 btcpp_ros2_interfaces)

install(TARGETS auv_mission_bt DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY trees DESTINATION share/${PROJECT_NAME})

ament_package()
