add_library(flashdb_fal)
target_sources(flashdb_fal PRIVATE
        src/fal.c
        src/fal_flash.c
        src/fal_partition.c
        src/fal_rtt.c
        port/fal_flash_stm32h7.cpp
        port/fal_flash_w25q64.cpp
)
target_include_directories(flashdb_fal PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/inc)
target_link_libraries(flashdb_fal PUBLIC stm32cubemx flash)
