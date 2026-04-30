cmake_minimum_required(VERSION 3.14)
project(robot_state_ros2)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_subdirectory(../../core ${CMAKE_CURRENT_BINARY_DIR}/core)

add_executable(robot_state_node src/robot_state_node.cpp)

ament_target_dependencies(robot_state_node
  rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs
)
target_link_libraries(robot_state_node
  robot_state_core
  yaml-cpp
)

install(TARGETS robot_state_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
