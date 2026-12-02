/*
 * Shared scenario set-ups. See sim_scenario.h.
 */
#include "sim_scenario.h"

#include "sim_room.h"

void sim_scenario_square(sim_world_t *w, nav_cmd_t *mission)
{
    sim_room_build(w, ROOM_EMPTY, 0);
    sim_set_pose(w, 4.5f, 2.0f, 0.0f);
    *mission = (nav_cmd_t){
        .type  = NAV_CMD_MISSION_SQUARE,
        .speed = 0.3f,
        .value = 1.0f,
    };
}
