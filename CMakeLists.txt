cmake_minimum_required(VERSION 3.20)
project(SwarmSimEW VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Strict defense-grade compiler warnings
add_library(swarmsim_warnings INTERFACE)
if(MSVC)
    target_compile_options(swarmsim_warnings INTERFACE /W4 /permissive-)
else()
    target_compile_options(swarmsim_warnings INTERFACE -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion)
endif()

# Core C++20 Simulation Library
add_library(swarmsim_core STATIC
    src/physics/kinematics.cpp
    src/ew/ew_environment.cpp
    src/ew/comm_network.cpp
    src/gnc/ekf_navigator.cpp
    src/gnc/path_planner.cpp
    src/gnc/collision_avoidance.cpp
    src/swarm/task_allocator.cpp
    src/engine/blackbox.cpp
    src/engine/simulation.cpp
)

target_include_directories(swarmsim_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(swarmsim_core PRIVATE swarmsim_warnings)

# Main Engine Binary (Bridge / Benchmark / Headless)
add_executable(swarmsim_engine src/main_cli.cpp)
target_link_libraries(swarmsim_engine PRIVATE swarmsim_core swarmsim_warnings)
if(MINGW)
    target_link_options(swarmsim_engine PRIVATE -static -static-libgcc -static-libstdc++)
endif()

# Verification & Validation Test Suite (CTest)
enable_testing()
add_executable(swarmsim_tests
    tests/test_suite.cpp
)
target_link_libraries(swarmsim_tests PRIVATE swarmsim_core swarmsim_warnings)
if(MINGW)
    target_link_options(swarmsim_tests PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME SwarmSim_VV_Suite COMMAND swarmsim_tests)
