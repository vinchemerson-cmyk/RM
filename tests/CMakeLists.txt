cmake_minimum_required(VERSION 3.22)
project(infantry_control_tests LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()
add_executable(vision_protocol_tests vision_protocol_tests.c ../Modules/communication/vision_protocol.c)
target_include_directories(vision_protocol_tests PRIVATE ../Modules)
add_test(NAME vision_protocol_v4 COMMAND vision_protocol_tests)
add_executable(control_tests control_tests.cpp
    ../Modules/imu/AttitudeEstimator.cpp
    ../Modules/algorithm/LQI/lqi_controller.cpp
    ../Modules/algorithm/LADRC/ladrc.cpp
    ../Modules/algorithm/PID/pid.cpp)
target_include_directories(control_tests PRIVATE ../Application ../Modules ../BSP)
target_compile_options(control_tests PRIVATE -Wall -Wextra -Werror)
foreach(suite estimator target follow freshness remote coupled cardinal wheel_feedforward sbus examen platform_pitch encoder_telemetry aim_pitch_sysid sine_tracking feeder_continuous)
    add_test(NAME ${suite} COMMAND control_tests ${suite})
endforeach()

# Exercise the real C queue implementation; stubs supply only RTOS time/critical-section glue.
add_executable(message_center_tests message_center_tests.cpp ../Modules/message_center/message_center.c)
target_include_directories(message_center_tests PRIVATE stubs ../Modules)
target_compile_options(message_center_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME message_center_timestamps COMMAND message_center_tests)
