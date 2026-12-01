add_library(zenith_motor motor_base.cpp dm_motor.cpp dji_m3508.cpp)
target_include_directories(zenith_motor PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_motor PUBLIC stm32cubemx utility logging onepid)
