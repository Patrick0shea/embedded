# car_core: the car's control, safety and navigation logic in plain C.
#
# No ESP-IDF or FreeRTOS headers are used here, so the same files also
# compile natively with a host gcc (e.g. for unit tests).
idf_component_register(
    SRCS "car_config.c" "estimator.c" "control.c" "safety.c"
         "ranger.c" "navigator.c" "car_app.c"
    INCLUDE_DIRS "include"
)
