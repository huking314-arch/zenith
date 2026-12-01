add_library(willow_shell_task shell_task.cpp)
target_include_directories(willow_shell_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(willow_shell_task PUBLIC
        stm32cubemx
        windshell
        flashdb
        willow_cmd
        flash
        logging
        willow_arm_task
        willow_state
)
