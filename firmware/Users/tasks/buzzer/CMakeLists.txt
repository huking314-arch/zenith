add_library(willow_buzzer_task buzzer_task.cpp)
target_include_directories(willow_buzzer_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(willow_buzzer_task PUBLIC
        stm32cubemx
        buzzer
        willow_cmd
)
