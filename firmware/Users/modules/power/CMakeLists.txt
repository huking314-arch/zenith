add_library(zenith_power power.cpp power_outer.cpp)
target_include_directories(zenith_power PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_power PUBLIC stm32cubemx)
