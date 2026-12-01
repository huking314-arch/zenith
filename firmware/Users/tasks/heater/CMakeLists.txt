add_library(willow_heater_task heater_task.cpp)
target_include_directories(willow_heater_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(willow_heater_task PUBLIC
        stm32cubemx
        onepid
        bmi088
)
