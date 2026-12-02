# Top-level project CMakeLists.txt for ESP-IDF.
#
# This pulls in the ESP-IDF build system, which handles the ESP32
# toolchain, component discovery (the `main` component plus everything
# under `components/`), and flashing/monitoring targets.
#
#   components/car_core   plain-C control, safety, navigation (always)
#   components/car_sim    plain-C car/room physics (CAR_SIM builds only)
#
# Requires a configured ESP-IDF environment (run `. $IDF_PATH/export.sh`),
# then build with `idf.py build` or `idf.py -DCAR_SIM=1 build`.

cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# The simulator is never linked into firmware for the real car.
if(NOT CAR_SIM)
    set(EXCLUDE_COMPONENTS car_sim)
endif()

project(embedded_prj)
