# Host-side unit tests for the car_core logic.
#
# This is a STANDALONE host build, deliberately separate from the ESP-IDF
# firmware build: car_core is pure C with no ESP-IDF/FreeRTOS dependencies, so
# it compiles and runs natively with the host toolchain. ESP-IDF never picks
# this file up (it only reads the component's top-level CMakeLists.txt, not
# subdirectories), so the two builds don't interfere.
#
# Build and run from this directory with the CMake presets:
#   cmake --workflow --preset test          # or test-asan / test-release
# (see CMakePresets.json for the Debug / ASan / Release profiles).
cmake_minimum_required(VERSION 3.16)
project(car_core_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)

# All car_core logic, built once as a host library the tests link against.
file(GLOB CAR_CORE_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/../*.c)
add_library(car_core STATIC ${CAR_CORE_SRC})
target_include_directories(car_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../include)
target_link_libraries(car_core PUBLIC m)

enable_testing()

# Every test_*.c in this directory becomes one registered CTest case.
file(GLOB TEST_SRC CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test_*.c)
foreach(test_file ${TEST_SRC})
    get_filename_component(test_name ${test_file} NAME_WE)
    add_executable(${test_name} ${test_file})
    target_link_libraries(${test_name} PRIVATE car_core)
    add_test(NAME ${test_name} COMMAND ${test_name})
    set_tests_properties(${test_name} PROPERTIES TIMEOUT 5)
endforeach()
