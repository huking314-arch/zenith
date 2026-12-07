add_library(zenith_remote vt_remote.cpp)
target_include_directories(zenith_remote PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_remote
        PUBLIC stm32cubemx
        PRIVATE rpl::rpl windshell::windshell zenith_state logging
)
