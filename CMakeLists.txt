
cmake_minimum_required(VERSION 3.22)

# C language settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# Build configuration
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Project name
set(CMAKE_PROJECT_NAME Autonomous_Mobile_Robot)

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME})

message("Build type: " ${CMAKE_BUILD_TYPE})

enable_language(C ASM)

# Main executable
add_executable(${CMAKE_PROJECT_NAME})

# STM32CubeMX sources and configuration
add_subdirectory(cmake/stm32cubemx)

# Link directories
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE)

# User sources
target_sources(${CMAKE_PROJECT_NAME} PRIVATE)

# Include directories
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE)

# Compiler definitions
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE)

# Remove incorrect library dependency
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
)

# Echo Sentinel
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    echo/src/echo_sentinel_core.c
    echo/port/echo_sentinel_hal_stm32.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    echo/inc
)

# Quadrature encoder
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    quad/src/quad_core.c
    quad/port/quad_hal_stm32.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    quad/inc
)

# Stepper motor control
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    step/src/step_core.c
    step/port/step_hal_stm32.c
    step/port/step_demo.c
)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    step/inc
)

# FreeRTOS
include(rtos/freertos.cmake)

# Navigation system
include(nav/nav_app.cmake)

# Optimize firmware size while retaining debug symbols
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<COMPILE_LANGUAGE:C>:-Os>
)
