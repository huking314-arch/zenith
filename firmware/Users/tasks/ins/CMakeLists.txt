add_library(willow_ins_task ins_task.cpp)
target_include_directories(willow_ins_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(willow_ins_task PUBLIC
        stm32cubemx
        willow_algo
        bmi088
        willow_state
)