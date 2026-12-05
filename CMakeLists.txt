cmake_minimum_required(VERSION 3.18)

# create the project
project(pinalyzer)

set(CMAKE_BUILD_TYPE Debug)

add_subdirectory("lib/argtable3")
add_subdirectory("lib/dma")

file(GLOB SOURCES "src/*.c")

# ncurses with wide character support, needed by the interactive scope UI
find_path(NCURSESW_INCLUDE_DIR ncursesw/ncurses.h)
find_library(NCURSESW_LIBRARY ncursesw)
if(NOT NCURSESW_INCLUDE_DIR OR NOT NCURSESW_LIBRARY)
  message(FATAL_ERROR "ncursesw not found - install the libncurses-dev package")
endif()

add_executable(${PROJECT_NAME} ${SOURCES})

target_include_directories(${PROJECT_NAME} PUBLIC lib ${NCURSESW_INCLUDE_DIR})
target_link_libraries(${PROJECT_NAME} argtable3 dma m zip ${NCURSESW_LIBRARY})
target_compile_options(${PROJECT_NAME} PUBLIC -Wall -Wextra -Wpedantic -Wdouble-promotion)

set_property(TARGET ${PROJECT_NAME} PROPERTY CXX_STANDARD 20)
