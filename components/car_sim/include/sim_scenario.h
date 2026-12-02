/*
 * Scenario set-ups shared by the QEMU firmware (hal_sim.c) and the native
 * harness, so both run the identical world + mission.
 */
#pragma once

#include "car_types.h"
#include "sim_world.h"

/* Phase-1 demo: empty 8 x 6 m room, car at (4.5, 2.0) facing +x.
 * Mission: 1 m square with left turns at 0.3 m/s, then straight on at
 * the same speed until the safety layer stops it in front of the x = 8 m
 * wall. */
void sim_scenario_square(sim_world_t *w, nav_cmd_t *mission);
