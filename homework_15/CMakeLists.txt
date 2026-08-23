cmake_minimum_required(VERSION 3.20)

include(FetchContent)

FetchContent_Declare(
    nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

FetchContent_MakeAvailable(nlohmann_json)

add_library(
    homework15_core
    src/solvers/analytical_solver.cpp
    src/solvers/table_solver.cpp
    src/config/factories.cpp
    src/config/file_config_loader.cpp
    src/providers/thread_safe_target_provider.cpp
    src/drone_physics.cpp
    src/mission_processor.cpp)

target_include_directories(homework15_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(homework15_core PUBLIC nlohmann_json::nlohmann_json)

target_compile_options(homework15_core PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_library(homework15_net src/net/tcp_socket.cpp src/net/http_client.cpp src/net/result_uploader.cpp)

target_include_directories(homework15_net PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(homework15_net PUBLIC nlohmann_json::nlohmann_json)

target_compile_options(homework15_net PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(homework15_cli src/main.cpp)

target_link_libraries(homework15_cli PRIVATE homework15_core)

target_compile_options(homework15_cli PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(homework15_upload src/upload_main.cpp)

target_link_libraries(homework15_upload PRIVATE homework15_net)

target_compile_definitions(homework15_upload PRIVATE DEFAULT_RESULTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")

target_compile_options(homework15_upload PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
    include(GoogleTest)

    FetchContent_Declare(
        googletest
        URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

    FetchContent_MakeAvailable(googletest)

    add_executable(homework15_tests tests/mission_tests.cpp tests/http_upload_test.cpp)

    target_link_libraries(homework15_tests PRIVATE homework15_core homework15_net GTest::gtest_main)

    target_compile_definitions(
        homework15_tests
        PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data")

    target_compile_options(homework15_tests PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

    gtest_discover_tests(homework15_tests DISCOVERY_MODE PRE_TEST)
endif()
