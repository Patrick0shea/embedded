# Registers the `main` component with the ESP-IDF build system.
#
# SRCS lists the C source files to compile; INCLUDE_DIRS exposes headers
# in this directory to other components. Add REQUIRES "<component>" to
# depend on IDF components such as driver, nvs_flash, esp_wifi, etc.

idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
)
