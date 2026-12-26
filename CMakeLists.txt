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
set(CMAKE_PROJECT_NAME Autonomous_Mobile_Robot)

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
    echo/src/echo_sentinel_core.c
    echo/port/echo_sentinel_hal_stm32.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE echo/inc)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    quad/src/quad_core.c
    quad/port/quad_hal_stm32.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE quad/inc)

set_source_files_properties(
    quad/src/quad_core.c
    quad/port/quad_hal_stm32.c
    echo/port/echo_sentinel_hal_stm32.c
    PROPERTIES COMPILE_OPTIONS "-O3")

    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    step/src/step_core.c
    step/port/step_hal_stm32.c
    step/port/step_demo.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE step/inc)
set_source_files_properties(
    step/src/step_core.c
    step/port/step_hal_stm32.c
    PROPERTIES COMPILE_OPTIONS "-O3")

    include(rtos/freertos.cmake)

    include(nav/nav_app.cmake)
