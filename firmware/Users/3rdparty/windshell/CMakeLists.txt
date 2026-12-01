cmake_minimum_required(VERSION 3.22)
project(windshell VERSION 0.1.0 LANGUAGES CXX)

include(CMakePackageConfigHelpers)
include(GNUInstallDirs)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

option(BUILD_WS_TEST "Deprecated alias for BUILD_TESTING" OFF)
option(BUILD_WS_EXAMPLE "Build WindShell examples" OFF)
option(BUILD_TESTING "Build WindShell tests" OFF)

if (BUILD_WS_TEST)
    message(DEPRECATION "BUILD_WS_TEST is deprecated; use BUILD_TESTING instead")
    set(BUILD_TESTING ON CACHE BOOL "Build WindShell tests" FORCE)
endif ()

include(CTest)

add_library(windshell INTERFACE)
add_library(windshell::windshell ALIAS windshell)
target_include_directories(
    windshell
    INTERFACE
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>"
)
target_compile_features(windshell INTERFACE cxx_std_20)

if (BUILD_TESTING)
    include(FindGoogleTest)
    add_subdirectory(tests)
endif ()

if (BUILD_WS_EXAMPLE)
    add_subdirectory(examples)
endif ()

set(WINDSHELL_INSTALL_CMAKEDIR "${CMAKE_INSTALL_LIBDIR}/cmake/windshell")

install(TARGETS windshell EXPORT windshellTargets)
install(DIRECTORY include/ DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(
    EXPORT windshellTargets
    FILE windshellTargets.cmake
    NAMESPACE windshell::
    DESTINATION "${WINDSHELL_INSTALL_CMAKEDIR}"
)

configure_package_config_file(
    cmake/windshellConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/windshellConfig.cmake"
    INSTALL_DESTINATION "${WINDSHELL_INSTALL_CMAKEDIR}"
)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/windshellConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}"
    COMPATIBILITY SameMajorVersion
    ARCH_INDEPENDENT
)
install(
    FILES
        "${CMAKE_CURRENT_BINARY_DIR}/windshellConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/windshellConfigVersion.cmake"
    DESTINATION "${WINDSHELL_INSTALL_CMAKEDIR}"
)
