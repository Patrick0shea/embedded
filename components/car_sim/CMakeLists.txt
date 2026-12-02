# car_sim: plain-C physics of the robot car, its sensors and the rooms.
#
# Linked only into the CAR_SIM firmware build (as the "hardware" behind
# hal_sim.c) and into the native harness in sim/. The top-level
# CMakeLists.txt excludes this component from board builds.
idf_component_register(
    SRCS "sim_world.c" "sim_room.c" "sim_scenario.c"
    INCLUDE_DIRS "include"
    REQUIRES car_core
)
