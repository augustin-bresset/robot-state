cmake_minimum_required(VERSION 3.10)
project(robot_state_ros1)

set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED COMPONENTS
  roscpp std_msgs geometry_msgs nav_msgs sensor_msgs
)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# robot_state_core is built alongside; adjust path if installed system-wide.
add_subdirectory(../../core ${CMAKE_CURRENT_BINARY_DIR}/core)

catkin_package()

add_executable(robot_state_node src/robot_state_node.cpp)

target_include_directories(robot_state_node PRIVATE
  ${catkin_INCLUDE_DIRS}
)
target_link_libraries(robot_state_node
  ${catkin_LIBRARIES}
  robot_state_core
  yaml-cpp
)
