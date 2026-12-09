add_library(zenith_stubs STATIC stubs.cpp)
target_link_libraries(zenith_stubs PRIVATE stm32cubemx)
