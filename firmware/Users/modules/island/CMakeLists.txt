add_library(zenith_island STATIC island.cpp)
target_include_directories(zenith_island PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_island
        PUBLIC stm32cubemx
        PRIVATE zenith_motor logging
)
