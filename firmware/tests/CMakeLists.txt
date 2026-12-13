cmake_minimum_required(VERSION 3.22)
project(zenith_sc3_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(sc3_power_limiter
    sc3_power_limiter.cpp
    ../Users/algo/ChassisPowerLimiter.cpp
)
target_include_directories(sc3_power_limiter PRIVATE ../Users/algo)

if (MSVC)
    target_compile_options(sc3_power_limiter PRIVATE /W4 /WX)
else()
    target_compile_options(sc3_power_limiter PRIVATE -Wall -Wextra -Werror)
endif()

enable_testing()
add_test(NAME sc3_power_limiter COMMAND sc3_power_limiter)
