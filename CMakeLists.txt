cmake_minimum_required(VERSION 3.16)
project(OpenRoboticsToolkit VERSION 0.2.0 LANGUAGES CXX)

add_library(ort INTERFACE)
target_include_directories(ort INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(ort INTERFACE cxx_std_17)

option(ORT_BUILD_TESTS "Build native tests" ON)
option(ORT_BUILD_EXAMPLES "Build native examples" ON)

if(ORT_BUILD_TESTS)
    enable_testing()
    add_executable(ort_tests tests/test_main.cpp)
    target_link_libraries(ort_tests PRIVATE ort)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(ort_tests PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME ort_tests COMMAND ort_tests)
endif()

if(ORT_BUILD_EXAMPLES)
    add_executable(native_pid_demo examples/native_pid_demo.cpp)
    target_link_libraries(native_pid_demo PRIVATE ort)
endif()
