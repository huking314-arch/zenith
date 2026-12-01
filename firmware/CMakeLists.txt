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

option(BUILD_SHARED_LIBS OFF)
option(BUILD_CLOUD_CLIENT OFF)
option(BUILD_TESTS OFF)
option(BUILD_EXAMPLES OFF)
option(BUILD_EXAMPLE OFF)

# Define the build type
if (NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif ()

# Set the project name
set(CMAKE_PROJECT_NAME willow)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

option(ROTATE_LOG_BUFFER "" ON)
option(FLORID_ENABLE_H7_STATE_DIAG "Enable temporary H7 arm/FDCAN state diagnostics" OFF)
option(USB_ONLY "Use USB CDC instead of UART7 for host communication" OFF)
option(FRICTION_TEST "Friction test — single DM motor on classic CAN" OFF)
set(FLORID_TRAITS "WILLOW" CACHE STRING "Robot traits for gravity model: PANTHERA, WILLOW, or BERNIE")
set_property(CACHE FLORID_TRAITS PROPERTY STRINGS PANTHERA WILLOW BERNIE)
if (NOT FLORID_TRAITS STREQUAL "PANTHERA" AND NOT FLORID_TRAITS STREQUAL "WILLOW" AND NOT FLORID_TRAITS STREQUAL "BERNIE")
    message(FATAL_ERROR "FLORID_TRAITS must be PANTHERA, WILLOW, or BERNIE, got '${FLORID_TRAITS}'")
endif ()
message(STATUS "FLORID_TRAITS: ${FLORID_TRAITS}")
message(STATUS "FLORID_ENABLE_H7_STATE_DIAG: ${FLORID_ENABLE_H7_STATE_DIAG}")
message(STATUS "USB_ONLY: ${USB_ONLY}")
message(STATUS "FRICTION_TEST: ${FRICTION_TEST}")

if (USB_ONLY)
    add_compile_definitions(USB_ONLY)
endif ()

if (FRICTION_TEST)
    add_compile_definitions(FRICTION_TEST)
endif ()

# Enable CMake support for ASM and C languages
enable_language(C ASM CXX)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

add_subdirectory(Users)

add_subdirectory(../../5_Protocols ${CMAKE_CURRENT_BINARY_DIR}/usb_protocols)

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
        ${CMAKE_CURRENT_SOURCE_DIR}/Users/3rdparty/lvgl/src
)

# Add project symbols (macros)
add_compile_definitions(
        $<$<BOOL:${USB_ONLY}>:USB_ONLY>
        $<$<BOOL:${FRICTION_TEST}>:FRICTION_TEST>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
        stm32cubemx
        willow_state
        willow_cmd
        flashdb
        logging
        lvgl

        -Wl,--whole-archive
        willow_arm_task
        willow_buzzer_task
        4pi_led_task
        $<$<NOT:$<BOOL:${FRICTION_TEST}>>:$<$<NOT:$<BOOL:${USB_ONLY}>>:willow_lcd_task>>
        $<$<NOT:$<BOOL:${FRICTION_TEST}>>:$<$<NOT:$<BOOL:${USB_ONLY}>>:willow_ins_task>>
        $<$<NOT:$<BOOL:${FRICTION_TEST}>>:$<$<NOT:$<BOOL:${USB_ONLY}>>:willow_heater_task>>
        willow_shell_task
        $<$<NOT:$<BOOL:${FRICTION_TEST}>>:$<$<NOT:$<BOOL:${USB_ONLY}>>:willow_comm_task>>
        $<$<NOT:$<BOOL:${FRICTION_TEST}>>:$<$<BOOL:${USB_ONLY}>:willow_usb_comm_task>>
        #willow_vofa_task
        -Wl,--no-whole-archive
)
