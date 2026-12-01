add_library(zenith_arm_task arm_task.cpp)
target_include_directories(zenith_arm_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_arm_task PUBLIC
        stm32cubemx zenith_motor zenith_state zenith_algo ruckig logging
)
