cmake_minimum_required(VERSION 3.14)
project(robot_state_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)

add_library(robot_state_core
    src/pipeline_manager.cpp
)

target_include_directories(robot_state_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(robot_state_core PUBLIC Eigen3::Eigen)

# Tests
enable_testing()
add_executable(test_slip test/test_slip.cpp)
target_link_libraries(test_slip PRIVATE robot_state_core)
add_test(NAME test_slip COMMAND test_slip)
