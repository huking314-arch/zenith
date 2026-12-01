add_library(zenith_algo INTERFACE)
target_include_directories(zenith_algo INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_algo INTERFACE gcem stm32cubemx)
