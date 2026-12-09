cmake_minimum_required(VERSION 3.22)

set(CMAKE_PROJECT_NAME zenith_firmware)
project(${CMAKE_PROJECT_NAME} LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

# Build only the embedded libraries, not host programs or cloud clients.
option(BUILD_SHARED_LIBS "Build shared libraries" OFF)
option(BUILD_CLOUD_CLIENT "Build the Ruckig cloud client" OFF)
option(BUILD_TESTS "Build third-party tests" OFF)
option(BUILD_EXAMPLES "Build third-party examples" OFF)

add_executable(${CMAKE_PROJECT_NAME})
option(ZENITH_ENABLE_VOFA "Build VOFA+ telemetry task" OFF)

add_subdirectory(cmake/stm32cubemx)
add_subdirectory(Users)

list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)
target_link_libraries(${CMAKE_PROJECT_NAME}
        stm32cubemx zenith_state zenith_cmd zenith_power zenith_motor zenith_remote flashdb logging

        # Pull in the strong task entry points that replace CubeMX's weak stubs.
        -Wl,--whole-archive
        zenith_arm_task
        zenith_chassis_task
        zenith_remote_task
        zenith_buzzer_task
        zenith_led_task
        zenith_ins_task
        zenith_heater_task
        zenith_shell_task
        zenith_stubs
        $<$<BOOL:${ZENITH_ENABLE_VOFA}>:zenith_vofa_task>
        -Wl,--no-whole-archive
)
