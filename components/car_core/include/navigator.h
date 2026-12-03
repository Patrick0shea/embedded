/*
 * Navigator: turns commands into a speed + heading set-point.
 *
 *  IDLE     hold still, hold heading
 *  REMOTE   streamed DRIVE commands from the host / planner; each one sets
 *           a speed and a heading (absolute gyro heading, or relative to the
 *           heading at the moment the command lands)
 *  MISSION  a short on-board script of legs (drive a distance, turn in
 *           place, drive until the safety layer stops us). Used for the
 *           square demo and the scripted scenarios. Without encoders,
 *           distance is the model-estimated distance (estimator.h).
 */
#pragma once

#include "car_config.h"
#include "car_types.h"
#include "estimator.h"

typedef enum {
    NAV_IDLE = 0,
    NAV_REMOTE,
    NAV_MISSION,
} nav_mode_t;

typedef enum {
    LEG_DRIVE,           /* value = distance (m)                 */
    LEG_TURN,            /* value = heading change (rad, + left)  */
    LEG_UNTIL_BLOCKED,   /* drive until the safety layer stops us */
} leg_type_t;

typedef struct {
    leg_type_t type;
    float      speed;    /* m/s */
    float      value;
} nav_leg_t;

#define NAV_MAX_LEGS 16

typedef struct {
    nav_mode_t mode;
    /* mission */
    nav_leg_t legs[NAV_MAX_LEGS];
    int       n_legs;
    int       leg;           /* current leg; == n_legs when finished     */
    bool      leg_started;
    bool      settling;      /* leg done; waiting for the car to stop     */
    float     leg_dist0;     /* estimator distance at leg start           */
    int64_t   leg_t0;
    int64_t   still_since;   /* for "stopped/settled for a while" checks  */
    float     base_yaw;      /* heading reference shared by mission legs  */
    bool      done;          /* mission finished (or aborted)            */
    bool      aborted;
    /* remote */
    int64_t   t_last_cmd;
    uint32_t  last_seq;
    /* outputs */
    float     v_sp;
    float     yaw_sp;
    bool      hold;
} navigator_t;

void nav_init(navigator_t *n);

/* Apply a command (called when it reaches the control task). */
void nav_command(navigator_t *n, const nav_cmd_t *cmd,
                 const estimator_t *e, int64_t now_us);

/* Update the set-points for this tick. `reason`/`v_allowed` are the safety
 * layer's verdict from the previous tick. */
void nav_step(navigator_t *n, const car_config_t *c, const estimator_t *e,
              safety_reason_t reason, float v_allowed, int64_t now_us);

/* True when in REMOTE mode and the last command is older than the timeout. */
bool nav_remote_stale(const navigator_t *n, const car_config_t *c,
                      int64_t now_us);
