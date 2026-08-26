cmake_minimum_required(VERSION 3.20)

add_executable(homework16 src/main.cpp)

target_compile_options(homework16 PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra>)
