cmake_minimum_required(VERSION 3.20)

include(FetchContent)

FetchContent_Declare(
    nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

FetchContent_MakeAvailable(nlohmann_json)

add_library(
    homework09_core
    src/solvers/analytical_solver.cpp
    src/solvers/table_solver.cpp
    src/config/factories.cpp
    src/config/file_config_loader.cpp
    src/providers/json_target_provider.cpp
    src/mission_processor.cpp)

target_include_directories(homework09_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(homework09_core PUBLIC nlohmann_json::nlohmann_json)

target_compile_options(homework09_core PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(homework09_cli src/main.cpp)

target_link_libraries(homework09_cli PRIVATE homework09_core)

target_compile_options(homework09_cli PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
    include(GoogleTest)

    FetchContent_Declare(
        googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

    FetchContent_MakeAvailable(googletest)

    add_executable(homework09_tests tests/mission_tests.cpp)

    target_link_libraries(homework09_tests PRIVATE homework09_core GTest::gtest_main)

    target_compile_definitions(
        homework09_tests
        PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")

    target_compile_options(homework09_tests PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

    gtest_discover_tests(homework09_tests DISCOVERY_MODE PRE_TEST)
endif()
