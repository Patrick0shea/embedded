# Top-level project CMakeLists.txt for ESP-IDF.
#
# This pulls in the ESP-IDF build system, which handles the ESP32
# toolchain, component discovery (the `main` component plus everything
# under `components/`), and flashing/monitoring targets.
#
#   components/car_core   plain-C control, safety and navigation logic
#
# Requires a configured ESP-IDF environment (run `. $IDF_PATH/export.sh`),
# then build with `idf.py build`.

cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(embedded_prj)
