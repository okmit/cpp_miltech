cmake_minimum_required(VERSION 3.20)

include(FetchContent)

FetchContent_Declare(
    nlohmann_json
    URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)

FetchContent_MakeAvailable(nlohmann_json)

find_package(PkgConfig REQUIRED)
pkg_check_modules(GPIOD REQUIRED IMPORTED_TARGET libgpiod)

set(MAVLINK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/c_library_v2")
if(NOT EXISTS "${MAVLINK_DIR}/common/mavlink.h")
    find_package(Git REQUIRED)
    execute_process(
        COMMAND ${GIT_EXECUTABLE} clone --depth 1 https://github.com/mavlink/c_library_v2.git
                "${MAVLINK_DIR}"
        RESULT_VARIABLE MAVLINK_CLONE_RC)
    if(NOT MAVLINK_CLONE_RC EQUAL 0)
        message(FATAL_ERROR "failed to clone mavlink/c_library_v2 into ${MAVLINK_DIR}")
    endif()
endif()

add_library(
    homework17_core
    src/solvers/analytical_solver.cpp
    src/solvers/table_solver.cpp
    src/config/factories.cpp
    src/config/uart_config_loader.cpp
    src/providers/thread_safe_target_provider.cpp
    src/drone_physics.cpp
    src/mission_processor.cpp
    src/uart.cpp
    src/gpio_out.cpp
    src/mavlink_udp.cpp)

target_include_directories(homework17_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(homework17_core SYSTEM PRIVATE ${MAVLINK_DIR})

target_link_libraries(homework17_core PUBLIC PkgConfig::GPIOD nlohmann_json::nlohmann_json)

target_compile_options(homework17_core PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(homework17 src/main.cpp)

target_link_libraries(homework17 PRIVATE homework17_core)

target_compile_definitions(
    homework17
    PRIVATE
        BALLISTIC_TABLE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/ballistic_table.txt"
        DEFAULT_SIMULATION_PATH="${CMAKE_CURRENT_SOURCE_DIR}/data/simulation.json")

target_compile_options(homework17 PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)
