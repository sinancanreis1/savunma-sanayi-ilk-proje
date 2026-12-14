cmake_minimum_required(VERSION 3.20)
project(VetronicsSimJ1939 VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Strict MISRA-oriented warnings for embedded C and modern C++20
add_library(vetronics_c_warnings INTERFACE)
add_library(vetronics_cxx_warnings INTERFACE)
if(MSVC)
    target_compile_options(vetronics_c_warnings INTERFACE /W4)
    target_compile_options(vetronics_cxx_warnings INTERFACE /W4 /permissive-)
else()
    target_compile_options(vetronics_c_warnings INTERFACE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
    target_compile_options(vetronics_cxx_warnings INTERFACE -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion)
endif()

# Zero-allocation Embedded C11 Protocol Stack (SAE J1939 + ISO 14229 UDS)
add_library(vetronics_c_stack STATIC
    src/c_stack/j1939.c
    src/c_stack/uds.c
)
target_include_directories(vetronics_c_stack PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vetronics_c_stack PRIVATE vetronics_c_warnings)

# C++20 Multi-ECU & Virtual CAN Bus Simulation Core
add_library(vetronics_core STATIC
    src/bus/virtual_can_bus.cpp
    src/nodes/ecu_nodes.cpp
    src/sim/vehicle_sim.cpp
)
target_include_directories(vetronics_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vetronics_core PUBLIC vetronics_c_stack PRIVATE vetronics_cxx_warnings)

# Main Engine Executable (Standalone statically linked on MinGW)
add_executable(vetronics_engine src/main_vetronics.cpp)
target_link_libraries(vetronics_engine PRIVATE vetronics_core vetronics_cxx_warnings)
if(MINGW)
    target_link_options(vetronics_engine PRIVATE -static -static-libgcc -static-libstdc++)
endif()

# Verification & Validation Test Suite (CTest)
enable_testing()
add_executable(vetronics_tests tests/test_vetronics.cpp)
target_link_libraries(vetronics_tests PRIVATE vetronics_core vetronics_cxx_warnings)
if(MINGW)
    target_link_options(vetronics_tests PRIVATE -static -static-libgcc -static-libstdc++)
endif()
add_test(NAME Vetronics_J1939_UDS_VV_Suite COMMAND vetronics_tests)
