add_library(logging logging.cpp)
target_include_directories(logging PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(logging PUBLIC stm32cubemx utility)

set(ROTATE_LOG_BUFFER ON)

if(ROTATE_LOG_BUFFER)
    target_compile_definitions(logging PUBLIC ROTATE_LOG_BUFFER)
endif()
