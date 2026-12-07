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
set(CMAKE_PROJECT_NAME robot_clone)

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
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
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
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    bsp/bsp.c
    bsp/bsp_apds/bsp_apds.c
    bsp/bsp_esp32/bsp_esp32.c
    bsp/bsp_gauge/bsp_gauge.c
    bsp/bsp_i2c/bsp_i2c.c
    bsp/bsp_imu/bsp_imu.c
    bsp/bsp_motors/bsp_motors.c
    bsp/bsp_neopixel/bsp_neopixel.c
    bsp/bsp_servo/bsp_servo.c
    bsp/bsp_tof/bsp_tof.c
    app/app.c
    app/app_timers.c
    app/manual/manual.c
    app/mission/mission.c
    app/shell/shell.c
    app/stats/stats.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    bsp
    bsp/bsp_apds
    bsp/bsp_esp32
    bsp/bsp_gauge
    bsp/bsp_i2c
    bsp/bsp_imu
    bsp/bsp_motors
    bsp/bsp_neopixel
    bsp/bsp_servo
    bsp/bsp_tof
    app
    app/manual
    app/mission
    app/shell
    app/stats
)
