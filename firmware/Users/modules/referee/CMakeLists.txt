add_library(zenith_referee STATIC referee.cpp referee_ui.cpp referee_status_ui.cpp)
target_include_directories(zenith_referee PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_referee PUBLIC
        stm32cubemx
        zenith_state
        logging
)
target_link_libraries(zenith_referee PRIVATE rpl::rpl)
