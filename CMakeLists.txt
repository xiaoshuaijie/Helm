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
set(CMAKE_PROJECT_NAME CtrBoard-H7_ALL)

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
option(GIMBAL_YAW_OMEGA_TEST "Set signed yaw rate steps in Watch for speed PID tuning" OFF)
option(GIMBAL_IDENT_SIMPLE "Enable gimbal-mbc-ident-pack hook and live RAM tuning" OFF)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<BOOL:${GIMBAL_YAW_OMEGA_TEST}>:GIMBAL_YAW_OMEGA_TEST=1>
    $<$<BOOL:${GIMBAL_IDENT_SIMPLE}>:GIMBAL_IDENT_SIMPLE=1>
)
if(GIMBAL_IDENT_SIMPLE)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        "${CMAKE_CURRENT_LIST_DIR}/SysID/reference/gimbal-mbc-ident-pack"
    )
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# RTT channel 0 uses the default .bss in non-cacheable DTCMRAM.
set(LIBXR_RTT_ENABLE ON)
set(LIBXR_RTT_UP0_BUFFER_SIZE 1024)
set(LIBXR_RTT_DOWN0_BUFFER_SIZE 128)
set(LIBXR_RTT_ENABLE_CACHE_OPS OFF)

# Add LibXR
include(${CMAKE_CURRENT_LIST_DIR}/cmake/LibXR.CMake)

if(NOT EXISTS "${LIBXR_SOURCE_DIR}/src/driver/debug/rtt_uart.hpp")
    message(FATAL_ERROR
        "The selected LibXR checkout lacks RTT support. Restore the pinned submodule with\n"
        "git submodule update --init --recursive -- Middlewares/Third_Party/LibXR")
endif()
