add_library(zenith_supercap STATIC supercap.cpp supercap_safety.cpp)
target_include_directories(zenith_supercap PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_supercap
        PUBLIC stm32cubemx zenith_state
        PRIVATE zenith_motor logging zenith_power
)
