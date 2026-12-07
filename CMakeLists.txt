cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)


# Define the build type
if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif ()

# Set the project name
set(CMAKE_PROJECT_NAME infantry_H723)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# One source tree, two board profiles; C peripheral initialization and C++ modules see the same role.
set(INFANTRY_BOARD_GIMBAL "1" CACHE STRING "Board role: 1=gimbal, 0=chassis")
set_property(CACHE INFANTRY_BOARD_GIMBAL PROPERTY STRINGS 1 0)
if(NOT INFANTRY_BOARD_GIMBAL MATCHES "^[01]$")
    message(FATAL_ERROR "INFANTRY_BOARD_GIMBAL must be 0 or 1")
endif()

option(INFANTRY_M2006_CAN1_BENCH "Build a standalone M2006 CAN1 bench image" OFF)
if(INFANTRY_M2006_CAN1_BENCH AND NOT INFANTRY_BOARD_GIMBAL STREQUAL "0")
    message(FATAL_ERROR "The M2006 CAN1 bench requires the chassis Classic CAN1 profile")
endif()

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# 编译器缓存：命中时直接复用上次的 .o，未安装 ccache 时自动跳过。
find_program(INFANTRY_CCACHE_PROGRAM ccache)
if(INFANTRY_CCACHE_PROGRAM)
    set(CMAKE_C_COMPILER_LAUNCHER "${INFANTRY_CCACHE_PROGRAM}")
    set(CMAKE_CXX_COMPILER_LAUNCHER "${INFANTRY_CCACHE_PROGRAM}")
    message(STATUS "ccache: ${INFANTRY_CCACHE_PROGRAM}")
else()
    message(STATUS "ccache: not found, build without cache")
endif()

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
if(INFANTRY_M2006_CAN1_BENCH)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Application/bench/M2006Can1Bench.cpp
        BSP/can/can.cpp
        Modules/motor/dji/dji.cpp
        Modules/motor/dji/dji_controller.cpp
        Modules/algorithm/PID/pid.cpp
    )
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        Application/Robot.cpp
        Application/RobotConfig.hpp
        Application/shoot/shoot.cpp
        Application/shoot/shoot.h
        Application/shoot/ShootConfig.hpp
        Application/shoot/shoot_control.h
        Modules/BUZZER/buzzer_task.cpp
        Modules/BUZZER/buzzer_task.h
        BSP/BUZZER/BUZZER.cpp
        BSP/BUZZER/BUZZER.h
        Application/Robot.h
        BSP/can/can.cpp
        BSP/can/can.h
        BSP/can/canConfig.h
        BSP/can/can_frame.h
        Core/Inc/board_can_config.h
        Application/gimbal/gimbal.cpp
        Application/gimbal/gimbal.h
        Application/gimbal/GimbalConfig.hpp
        Modules/imu/ExamenPitch.cpp
        Modules/algorithm/PID/pid.cpp
        Modules/algorithm/PID/pid.h
        Modules/algorithm/LQI/lqi_config.h
        Modules/algorithm/LQI/lqi.h
        Modules/algorithm/LQI/lqi.cpp
        Modules/algorithm/LQI/lqi_controller.h
        Modules/algorithm/LQI/lqi_controller.cpp
        Modules/algorithm/LADRC/ladrc.h
        Modules/algorithm/LADRC/ladrc.cpp
        Modules/communication/usb_serial_task.cpp
        Modules/communication/usb_serial_task.h
        Modules/communication/uart_serial_task.cpp
        Modules/communication/uart_serial_task.h
        Modules/communication/encoder_serial_task.cpp
        Modules/communication/encoder_serial_task.h
        Modules/communication/encoder_telemetry.h
        Modules/communication/vision_protocol.c
        Modules/communication/vision_protocol.h
        Modules/communication/vision_task.cpp
        Modules/communication/vision_task.h
        Modules/communication/interboard.cpp
        Modules/communication/interboard.h
        Modules/communication/interboard_wire.h
        Modules/rc/rc.cpp
        Modules/rc/rc.h
        Modules/safety/safety.cpp
        Modules/safety/safety.h
        BSP/usart/usart.cpp
        Modules/message_center/message_center.c
        BSP/log/bsp_log.c
        Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT.c
        Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_printf.c
        Modules/motor/dji/dji.cpp
        Modules/motor/dji/dji_controller.cpp
        Modules/motor/dji/dji.h
        Modules/motor/motor_common.h
        Application/chassis/chassis.cpp
        Application/chassis/chassis.h
        Application/chassis/feeder_control.h
        Modules/motor/dm/dmmotor.h
        Modules/motor/dm/dmmotor.cpp
        Application/chassis/chassis_control.h
        Modules/motor/target.h
        Application/chassis/ChassisConfig.h
        Application/RobotCommand.hpp
        Application/remote_command.h
        Application/gimbal/yaw_control.h
        Application/chassis/chassis_follow.h
        Modules/algorithm/angle_math.h
        Modules/imu/ImuConfig.hpp
        Modules/algorithm/KalmanFilter/kalmanFilter.hpp
        Modules/rc/FSi6xConfig.hpp
        Modules/rc/FSi6x.hpp
    )
endif()

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
target_compile_definitions(stm32cubemx INTERFACE INFANTRY_BOARD_GIMBAL=${INFANTRY_BOARD_GIMBAL})

# CMSIS-DSP is used by the normal firmware's control algorithms.
if(NOT INFANTRY_M2006_CAN1_BENCH)
    set(INFANTRY_CMSIS_DSP_PATH "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/CMSIS-DSP-1.18.0"
        CACHE PATH "CMSIS-DSP 1.18.0 source tree")
    set(CMSISCORE "${CMAKE_CURRENT_SOURCE_DIR}/Drivers/CMSIS")
    if(NOT EXISTS "${INFANTRY_CMSIS_DSP_PATH}/Source/CMakeLists.txt")
        message(FATAL_ERROR "CMSIS-DSP not found at ${INFANTRY_CMSIS_DSP_PATH}; set -DINFANTRY_CMSIS_DSP_PATH=<path>")
    endif()
    set(CMSISDSP_INSTALL OFF CACHE BOOL "Install CMSIS-DSP package" FORCE)
    add_subdirectory("${INFANTRY_CMSIS_DSP_PATH}/Source" "${CMAKE_BINARY_DIR}/cmsis-dsp")
    message(STATUS "CMSIS-DSP source: ${INFANTRY_CMSIS_DSP_PATH}")
endif()

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined include paths
        ${CMAKE_CURRENT_SOURCE_DIR}/Application
        ${CMAKE_CURRENT_SOURCE_DIR}/Modules
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP
        ${CMAKE_CURRENT_SOURCE_DIR}/BSP/log
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/SEGGER/RTT
        ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/SEGGER/Config
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
        stm32cubemx
        # Add user defined libraries
)
if(NOT INFANTRY_M2006_CAN1_BENCH)
    target_link_libraries(${CMAKE_PROJECT_NAME} CMSISDSP)
endif()
