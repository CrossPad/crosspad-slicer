# Host test for the Slicer's info line, no board: every sentence the line
# can show is measured in the line's font and must fit on it. Build and run:
#   cmake -S tests -B tests/build && cmake --build tests/build -j && ctest --test-dir tests/build
# LVGL is the platform checkout's managed component (the board's version, so
# the board's Montserrat 10), else -DLVGL_DIR=<path>, else it is fetched.
# Offline: -DFETCHCONTENT_SOURCE_DIR_CATCH2=<dir>.

cmake_minimum_required(VERSION 3.14)
project(crosspad-slicer-tests C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(LVGL_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../managed_components/lvgl__lvgl"
    CACHE PATH "LVGL source tree (the board builds 9.3.0)")

include(FetchContent)
FetchContent_Declare(
    Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG        v3.5.0
)
FetchContent_MakeAvailable(Catch2)

include(CTest)
include(Catch)

if(NOT EXISTS "${LVGL_DIR}/src/lv_init.c")
    FetchContent_Declare(
        lvgl
        GIT_REPOSITORY https://github.com/lvgl/lvgl.git
        GIT_TAG        v9.3.0
        GIT_SHALLOW    TRUE
        SOURCE_SUBDIR  none          # its sources only: built below with tests/lv_conf.h
    )
    FetchContent_MakeAvailable(lvgl)
    set(LVGL_DIR "${lvgl_SOURCE_DIR}" CACHE PATH "LVGL source tree (the board builds 9.3.0)" FORCE)
endif()
file(GLOB_RECURSE _lvgl_srcs "${LVGL_DIR}/src/*.c")
add_library(slicer_test_lvgl STATIC ${_lvgl_srcs})
target_compile_definitions(slicer_test_lvgl PUBLIC LV_CONF_INCLUDE_SIMPLE)
target_include_directories(slicer_test_lvgl PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${LVGL_DIR} ${LVGL_DIR}/src)
target_compile_options(slicer_test_lvgl PRIVATE -O1 -w)

add_executable(crosspad_slicer_tests test_info_line.cpp)
target_include_directories(crosspad_slicer_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../src)
target_compile_definitions(crosspad_slicer_tests PRIVATE
    SLICER_APP_SOURCE="${CMAKE_CURRENT_SOURCE_DIR}/../src/SlicerApp.cpp")
target_compile_options(crosspad_slicer_tests PRIVATE -Wall -Wextra -O2)
target_link_libraries(crosspad_slicer_tests PRIVATE slicer_test_lvgl Catch2::Catch2WithMain)
catch_discover_tests(crosspad_slicer_tests)
