add_library(willow_motor
        motor_base.cpp
        dm_motor.cpp
)

target_include_directories(willow_motor PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(willow_motor PUBLIC stm32cubemx utility)

if(FLORID_ENABLE_H7_STATE_DIAG)
    target_compile_definitions(willow_motor PUBLIC FLORID_ENABLE_H7_STATE_DIAG=1)
endif()
