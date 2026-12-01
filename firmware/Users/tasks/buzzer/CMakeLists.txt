add_library(zenith_buzzer_task buzzer_task.cpp)
target_include_directories(zenith_buzzer_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_buzzer_task PUBLIC
        stm32cubemx
        buzzer
        zenith_cmd
)
