add_library(flash
        flash.cpp
        kvdb_service.cpp
)
target_include_directories(flash PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(flash PUBLIC
        stm32cubemx
        flashdb
)
