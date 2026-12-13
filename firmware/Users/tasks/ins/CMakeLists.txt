add_library(zenith_ins_task ins_task.cpp)
target_include_directories(zenith_ins_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(zenith_ins_task PUBLIC
        stm32cubemx
        zenith_algo
        bmi088
        zenith_state
        logging
)
