add_library(zenith_vofa_task vofa_task.cpp)
target_include_directories(zenith_vofa_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_vofa_task PUBLIC
        stm32cubemx
        zenith_state
        zenith_algo
        logging
)
