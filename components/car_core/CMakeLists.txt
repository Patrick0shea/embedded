# car_core: the car's control, safety and navigation logic in plain C.
#
# No ESP-IDF or FreeRTOS headers are used here, so the same files also
# compile natively for the fast simulation sweeps (see sim/Makefile).
idf_component_register(
    SRCS "car_config.c" "estimator.c" "control.c" "safety.c"
         "ranger.c" "navigator.c" "car_app.c"
    INCLUDE_DIRS "include"
)
