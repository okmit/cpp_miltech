cmake_minimum_required(VERSION 3.20)

include(FetchContent)

FetchContent_Declare(
    nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

FetchContent_MakeAvailable(nlohmann_json)

find_package(PkgConfig REQUIRED)
pkg_check_modules(GPIOD REQUIRED IMPORTED_TARGET libgpiod)

add_library(
    homework11_core
    src/solvers/analytical_solver.cpp
    src/solvers/table_solver.cpp
    src/config/factories.cpp
    src/config/uart_config_loader.cpp
    src/providers/thread_safe_target_provider.cpp
    src/drone_physics.cpp
    src/mission_processor.cpp
    src/uart.cpp
    src/gpio_out.cpp)

target_include_directories(homework11_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(homework11_core PUBLIC PkgConfig::GPIOD nlohmann_json::nlohmann_json)

target_compile_options(homework11_core PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(student src/main.cpp)

target_link_libraries(student PRIVATE homework11_core)

target_compile_definitions(
    student
    PRIVATE
        BALLISTIC_TABLE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt"
        DEFAULT_SIMULATION_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/simulation.json")

target_compile_options(student PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)
