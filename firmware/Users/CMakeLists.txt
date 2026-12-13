add_subdirectory(3rdparty)
add_subdirectory(algo)
add_subdirectory(cmd)
add_subdirectory(modules)
add_subdirectory(state)
add_subdirectory(tasks)
add_subdirectory(utility)
# ---------------------------------------------------------------- final link
# CubeMX regenerates the root CMakeLists.txt and rewrites its
# target_link_libraries call, so declare the link list again here.
# Users/ is never touched by the code generator.
# Note: CMake forbids mixing plain and keyword signatures for one target,
# so this block uses the plain form like the generated files do.
if(TARGET zenith_firmware)
    target_link_libraries(zenith_firmware
            stm32cubemx
            zenith_state zenith_cmd zenith_power zenith_motor zenith_remote
            zenith_algo zenith_island zenith_referee zenith_supercap
            flashdb logging
            zenith_arm_task zenith_chassis_task zenith_remote_task
            zenith_buzzer_task zenith_led_task zenith_ins_task
            zenith_heater_task zenith_shell_task zenith_stubs)
    if(ZENITH_ENABLE_VOFA)
        target_link_libraries(zenith_firmware zenith_vofa_task)
    endif()
endif()
