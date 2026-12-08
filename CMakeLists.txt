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


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME motor-control)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    bsp/Src/bsp_motor_uart.c
    bsp/Src/bsp_wheel.c
    bsp/Src/bsp_grayscale.c
    bsp/Src/bsp_sensor_uart.c
    bsp/Src/bsp_bluetooth_uart.c
    component/Remote/remote_protocol.c
    application/RemoteControl/remote_control.c
    application/Chassis/chassis_control.c
    application/LineTrack/line_track.c
    bsp/Src/bsp_uart_callbacks.c
    component/Motor/wheel_encoder.c
    component/Grayscale/grayscale.c
    component/IMU/jy61p.c
    application/ModuleTest/module_test.c
    component/Motor/EMM_motor.c
    component/controller/quintic.c
    component/controller/PID.c
    application/Gimbal/gimbal_control.c
    application/Gimbal/vision_control.c
    application/Motor/motor_control.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    bsp/Inc
    component/Remote
    application/RemoteControl
    application/Chassis
    application/LineTrack
    component/Motor
    component/controller
    component/Grayscale
    component/IMU
    application/ModuleTest
    application/Gimbal
    application/Motor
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
