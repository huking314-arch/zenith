add_library(zenith_ui STATIC ui_dashboard.cpp)
target_include_directories(zenith_ui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_ui PUBLIC
        stm32cubemx
        zenith_state
        zenith_supercap
        zenith_island
        logging
)
