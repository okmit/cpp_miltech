cmake_minimum_required(VERSION 3.20)

include(FetchContent)

FetchContent_Declare(
    nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

FetchContent_MakeAvailable(nlohmann_json)

add_library(
    homework20_core
    src/guidance.cpp
    src/solvers/analytical_solver.cpp
    src/solvers/table_solver.cpp
    src/config/factories.cpp
    src/config/uart_config_loader.cpp
    src/providers/thread_safe_target_provider.cpp
    src/drone_physics.cpp
    src/mission_processor.cpp
    src/uart.cpp)

target_include_directories(homework20_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(homework20_core PUBLIC nlohmann_json::nlohmann_json)
target_compile_options(homework20_core PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(homework20 src/main.cpp)
target_link_libraries(homework20 PRIVATE homework20_core)
target_compile_definitions(
    homework20
    PRIVATE BALLISTIC_TABLE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt")
target_compile_options(homework20 PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(homework20_checker src/checker.cpp)
target_link_libraries(homework20_checker PRIVATE homework20_core)
target_compile_options(homework20_checker PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
    include(GoogleTest)
    FetchContent_Declare(
        googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
    FetchContent_MakeAvailable(googletest)

    add_executable(homework20_tests tests/guidance_tests.cpp)
    target_link_libraries(homework20_tests PRIVATE homework20_core GTest::gtest_main)
    target_compile_options(homework20_tests PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)
    gtest_discover_tests(homework20_tests DISCOVERY_MODE PRE_TEST)
endif()
