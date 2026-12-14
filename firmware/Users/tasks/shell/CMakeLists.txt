add_library(zenith_shell_task
    shell_task.cpp
    cmds_chassis.cpp
    cmds_system.cpp
)
target_include_directories(zenith_shell_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_shell_task PUBLIC
        stm32cubemx windshell::windshell flashdb zenith_cmd zenith_chassis_cmd flash logging zenith_motor zenith_algo zenith_power zenith_state zenith_ws2812 zenith_remote zenith_supercap zenith_island zenith_ins_task zenith_ui
)
