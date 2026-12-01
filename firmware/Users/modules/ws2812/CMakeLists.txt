add_library(4pi_ws2812 ws2812.cpp)
target_include_directories(4pi_ws2812 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(4pi_ws2812 PUBLIC stm32cubemx)