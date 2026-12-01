add_library(RPL INTERFACE)
target_include_directories(RPL INTERFACE ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty)
target_compile_features(RPL INTERFACE cxx_std_20)

add_library(rpl::rpl ALIAS RPL)