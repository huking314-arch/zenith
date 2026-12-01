add_library(flashdb)

target_sources(flashdb PRIVATE
        src/fdb.c
        src/fdb_file.c
        src/fdb_kvdb.c
        src/fdb_tsdb.c
        src/fdb_utils.c
)

target_include_directories(flashdb PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/inc)

add_subdirectory(fal)

target_link_libraries(flashdb PUBLIC flashdb_fal)