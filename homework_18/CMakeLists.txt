cmake_minimum_required(VERSION 3.20)

# Прошивка (firmware/) збирається idf.py, не цим CMake.
add_library(homework18_core firmware/main/device.cpp)

target_include_directories(homework18_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/firmware/main)

target_compile_options(homework18_core PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra>)

add_executable(homework18 src/main.cpp)

target_link_libraries(homework18 PRIVATE homework18_core)

target_compile_options(homework18 PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra>)
