add_library(bmi088 bmi088.cpp)
target_include_directories(bmi088 PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(bmi088 PUBLIC stm32cubemx)