add_library(buzzer buzzer.cpp)
target_include_directories(buzzer PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(buzzer PUBLIC stm32cubemx)