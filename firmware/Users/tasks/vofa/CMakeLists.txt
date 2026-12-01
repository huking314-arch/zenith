add_library(willow_vofa_task vofa_task.cpp)
target_include_directories(willow_vofa_task PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(willow_vofa_task PUBLIC
        stm32cubemx
        willow_state
)