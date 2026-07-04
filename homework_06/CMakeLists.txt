cmake_minimum_required(VERSION 3.20)

add_library(ballistics src/ballistics.cpp)

target_include_directories(ballistics PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_compile_options(ballistics PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(ballistics_cli src/main.cpp)

target_link_libraries(ballistics_cli PRIVATE ballistics)

target_compile_options(ballistics_cli PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra
                                              -Wpedantic>)

if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
    include(FetchContent)
    include(GoogleTest)

    FetchContent_Declare(
        googletest URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
                       DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

    FetchContent_MakeAvailable(googletest)

    add_executable(ballistics_tests tests/ballistics_tests.cpp)

    target_link_libraries(ballistics_tests PRIVATE ballistics GTest::gtest_main)

    target_compile_definitions(ballistics_tests
                               PRIVATE BALLISTICS_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")

    target_compile_options(ballistics_tests PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra
                                                    -Wpedantic>)

    gtest_discover_tests(ballistics_tests DISCOVERY_MODE PRE_TEST)
endif()
