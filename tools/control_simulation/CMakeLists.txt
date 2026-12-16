cmake_minimum_required(VERSION 3.24)
project(MiniRobotControlSimulation LANGUAGES CXX)

set(BUILD_TESTING OFF)
set(MICRO_ROBOT_BUILD_DESKTOP OFF)
set(MICRO_ROBOT_BUILD_BLE OFF)
set(MICRO_ROBOT_BUILD_REPLAY OFF)
set(MICRO_ROBOT_BUILD_MARKER_TOOLS OFF)
set(MICRO_ROBOT_BUILD_CALIBRATION OFF)
set(MICRO_ROBOT_BUILD_VISION OFF)
add_subdirectory(../../Mini_Robot desktop-core)

set(CODECELL_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../Mini_Robot/firmware/codecell-c6/include"
    CACHE PATH "CodeCell C6 portable headers (use the pinned firmware PR for the reference run)")
add_executable(control_simulation main.cpp)
set_target_properties(control_simulation PROPERTIES CXX_EXTENSIONS OFF)
target_compile_features(control_simulation PRIVATE cxx_std_20)
target_include_directories(control_simulation PRIVATE "${CODECELL_INCLUDE_DIR}")
target_link_libraries(control_simulation PRIVATE
    micro_robot_control_loop micro_robot_simulation micro_robot_tracking)
