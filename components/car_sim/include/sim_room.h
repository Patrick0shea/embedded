/*
 * Room layouts for the simulated classroom (~8 x 6 m). All layouts are
 * generated deterministically from a seed, so a (layout, seed) pair always
 * gives the same room.
 */
#pragma once

#include <stdint.h>

#include "sim_world.h"

typedef enum {
    ROOM_EMPTY = 0,   /* four walls only                                   */
    ROOM_CLASSROOM,   /* rows of desks (4 legs) + chairs (4 thin legs),
                         a solid teacher's desk, a walking person          */
    ROOM_CLUTTER,     /* randomly scattered chairs, stools, boxes, person  */
    ROOM_ANGLED,      /* cabinets and panels at steep angles to the walls  */
    ROOM_COUNT,
} sim_room_t;

#define ROOM_W 8.0f
#define ROOM_H 6.0f

/* Clear the world's obstacles and build the given layout. */
void sim_room_build(sim_world_t *w, sim_room_t layout, uint32_t seed);

const char *sim_room_name(sim_room_t layout);

/* Pick a random collision-free pose with `clearance` around the car.
 * Returns false if none found. */
bool sim_room_random_pose(sim_world_t *w, sim_rng_t *rng, float clearance,
                          float *x, float *y, float *yaw);
