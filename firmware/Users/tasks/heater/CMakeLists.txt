add_library(zenith_heater_task heater_task.cpp)
target_include_directories(zenith_heater_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_heater_task PUBLIC
        stm32cubemx
        onepid
        bmi088
)
