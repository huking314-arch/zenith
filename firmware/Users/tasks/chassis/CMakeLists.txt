add_library(zenith_chassis_task
    chassis_task.cpp
    chassis_fault.cpp
    chassis_remote.cpp
)
target_include_directories(zenith_chassis_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_chassis_task PUBLIC
        stm32cubemx zenith_motor zenith_chassis_cmd zenith_state zenith_algo zenith_cmd logging onepid
          zenith_island zenith_referee zenith_supercap zenith_ui zenith_power
)
