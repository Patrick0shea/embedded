# Registers the `main` component with the ESP-IDF build system.
#
# SRCS lists the C source files to compile; INCLUDE_DIRS exposes headers
# in this directory to other components. Add REQUIRES "<component>" to
# depend on IDF components such as driver, nvs_flash, esp_wifi, etc.

idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_timer esp_driver_gpio esp_driver_gptimer esp_driver_i2c esp_driver_ledc
)

# The HAL back-end is selected at build time:
#   idf.py build                 -> hal_board.c  (real MPU6050 + servos)
#   idf.py -DGIMBAL_SIM=1 build  -> hal_sim.c     (software-in-the-loop; QEMU)
if(GIMBAL_SIM)
    target_sources(${COMPONENT_LIB} PRIVATE "hal_sim.c")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE GIMBAL_SIM=1)
    message(STATUS "gimbal: software-in-the-loop HAL (hal_sim.c)")
else()
    target_sources(${COMPONENT_LIB} PRIVATE "hal_board.c")
    message(STATUS "gimbal: board HAL (hal_board.c)")
endif()
