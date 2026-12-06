# Registers the `main` component (the FreeRTOS firmware) with ESP-IDF.
#
# The control/safety/navigation logic lives in the plain-C component
# components/car_core; this component holds only the tasks, ISRs, queues
# and the hardware abstraction layer (hal_board.c).

idf_component_register(
    SRCS "main.c" "hal_board.c" "rc_link.c"
    INCLUDE_DIRS "."
    REQUIRES car_core
             esp_timer esp_driver_gpio esp_driver_gptimer esp_driver_i2c esp_driver_ledc
             esp_adc
             esp_wifi esp_netif esp_event nvs_flash lwip
)
