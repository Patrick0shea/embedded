# Registers the `main` component (the FreeRTOS firmware) with ESP-IDF.
#
# The control/safety/navigation logic lives in the plain-C component
# components/car_core; this component holds only the tasks, ISRs, queues
# and the hardware abstraction layer.
#
# The HAL back-end is selected at build time:
#   idf.py build               -> hal_board.c (real car, placeholder pins)
#   idf.py -DCAR_SIM=1 build   -> hal_sim.c + components/car_sim physics
#                                 (software-in-the-loop; runs under QEMU)

idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES car_core
             esp_timer esp_driver_gpio esp_driver_gptimer esp_driver_i2c esp_driver_ledc
             esp_adc
)

# Bench self-test instead of the normal firmware: idf.py -DCAR_SELFTEST=1 build
# (combine with -DCAR_SIM=1 to run it against the simulated car in QEMU).
if(CAR_SELFTEST)
    target_sources(${COMPONENT_LIB} PRIVATE "selftest.c")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAR_SELFTEST=1)
    message(STATUS "car: bench self-test build")
endif()

# CAR_SIM is only visible in this (second) pass, not in ESP-IDF's early
# requirements scan, so the HAL source and the car_sim dependency are
# attached here rather than through SRCS/REQUIRES.
if(CAR_SIM)
    target_sources(${COMPONENT_LIB} PRIVATE "hal_sim.c")
    target_link_libraries(${COMPONENT_LIB} PRIVATE idf::car_sim)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAR_SIM=1)
    # default scenario, e.g. -DSIM_SCENARIO="estop v=0.6 brake=1.5"
    if(SIM_SCENARIO)
        target_compile_definitions(${COMPONENT_LIB} PRIVATE CAR_SIM_SCENARIO="${SIM_SCENARIO}")
    endif()
    message(STATUS "car: software-in-the-loop HAL (hal_sim.c)")
else()
    target_sources(${COMPONENT_LIB} PRIVATE "hal_board.c")
    message(STATUS "car: board HAL (hal_board.c)")
endif()
