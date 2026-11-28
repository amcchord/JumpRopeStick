# Host-native C++ tests for code shared by the firmwares.
#
#   cmake -S tests/native -B build/native && cmake --build build/native && ctest --test-dir build/native --output-on-failure
#   (or simply: tools/run_tests.sh)
#
# Every tests/native/*_test.cpp becomes its own test executable. Tests may use:
#   - shared/jrs_protocol/include   (protocol, framing, generated telemetry schema)
#   - main/core                     (portable, Arduino-free robot logic)
#   - bridge/src/core               (portable, Arduino-free bridge logic)
# Sources in main/core/*.cpp and bridge/src/core/*.cpp are compiled into every test.
cmake_minimum_required(VERSION 3.16)
project(jrs_native_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)

add_compile_options(-Wall -Wextra -Werror=return-type -Wno-unused-parameter)
add_compile_definitions(MINITEST_MAIN JRS_NATIVE_TEST=1)

file(GLOB CORE_SOURCES
    ${REPO_ROOT}/main/core/*.cpp
    ${REPO_ROOT}/bridge/src/core/*.cpp)

file(GLOB TEST_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/*_test.cpp)

enable_testing()
foreach(test_src ${TEST_SOURCES})
    get_filename_component(test_name ${test_src} NAME_WE)
    add_executable(${test_name} ${test_src} ${CORE_SOURCES})
    target_include_directories(${test_name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${REPO_ROOT}/shared/jrs_protocol/include
        ${REPO_ROOT}/main/core
        ${REPO_ROOT}/bridge/src/core)
    add_test(NAME ${test_name} COMMAND ${test_name})
endforeach()

# End-to-end harness (not a ctest test itself): real bridge router + real robot
# link session on stdin/stdout, driven by tests/python/test_e2e_harness.py.
add_executable(jrs_link_harness ${CMAKE_CURRENT_SOURCE_DIR}/harness/link_harness.cpp ${CORE_SOURCES})
target_compile_definitions(jrs_link_harness PRIVATE MINITEST_NO_MAIN=1)
target_include_directories(jrs_link_harness PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${REPO_ROOT}/shared/jrs_protocol/include
    ${REPO_ROOT}/main/core
    ${REPO_ROOT}/bridge/src/core)
