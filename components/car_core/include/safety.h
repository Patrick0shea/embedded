/*
 * Safety layer: decides how fast the car is *allowed* to go.
 *
 * Inputs every control tick: recent ultrasonic echoes (kept as obstacle
 * points in the dead-reckoning frame, so they stay put as the car moves;
 * a point is forgotten when a later beam that covers it sees past it, or
 * after range_memory_s), the estimated speed, the bumper switches and the age of the
 * last remote command. Rules, highest priority first:
 *
 *   bumper       a switch closed -> instant stop, latched until a new command
 *   stale cmd    remote mode and no command for cmd_timeout_s -> stop
 *   e-brake      free distance < d_stop(v) -> brake, latched until stopped
 *                d_stop(v) = v * t_react + d_brake(v) + margin
 *                t_react   = forward revisit interval + echo time + control period
 *                d_brake   = v^2 / (2 a) for a pure deceleration limit; we use
 *                            the motor model (decel-limited first-order lag),
 *                            which adds up to v*tau at low speed
 *   governor     cap speed at governor_factor * v_safe(free), where v_safe
 *                is the speed whose d_stop equals the free distance.
 */
#pragma once

#include "car_config.h"
#include "car_types.h"
#include "estimator.h"

#define SAFETY_POINTS      128    /* remembered obstacle points          */
#define SAFETY_KEEP_M      2.0f   /* ignore echoes further than this     */
#define SAFETY_CLEAR_TOL_M 0.05f  /* "same range" tolerance               */
#define SAFETY_CLEAR_CORE  0.6f   /* fraction of the cone that proves
                                     free space when it sees past a point */

/* One remembered obstacle point, in the dead-reckoning frame. */
typedef struct {
    bool    valid;
    int64_t t_us;                 /* trigger time of the reading      */
    float   x, y;
} obs_point_t;

typedef struct {
    obs_point_t pt[SAFETY_POINTS];
    bool     ebrake;              /* latched emergency brake          */
    bool     bumped;              /* latched bumper stop              */
    float    free_m;              /* free distance ahead (m)          */
    int64_t  free_t_us;           /* trigger time of the freshest reading
                                     of the limiting obstacle            */
    float    stop_m;              /* d_stop at the current speed      */
    float    v_allowed;
    safety_reason_t reason;
    uint32_t ebrakes;
    int64_t  last_latency_us;     /* that reading's trigger -> brake cmd */
    int64_t  max_latency_us;
} safety_t;

void  safety_init(safety_t *s);

/* Store a new reading. `now_us` is when it reached the control task: the
 * pose at trigger time is back-projected from the current estimate. */
void  safety_on_range(safety_t *s, const car_config_t *c,
                      const estimator_t *e, const range_reading_t *r,
                      int64_t now_us);

/* Distance covered from speed v once the motors brake (no reaction time). */
float safety_brake_distance(const car_config_t *c, float v);

/* Stopping distance for speed v when the nearest obstacle is `free` away. */
float safety_stop_distance(const car_config_t *c, float v, float free);

/* Largest speed that can still stop within `free` metres. */
float safety_safe_speed(const car_config_t *c, float free);

/*
 * Evaluate the rules for this tick. v_request is the navigator's speed
 * set-point; remote/stale describe the command link. Returns the allowed
 * speed (0 when stopping) and sets s->reason.
 */
float safety_update(safety_t *s, const car_config_t *c, const estimator_t *e,
                    int64_t now_us, uint8_t bumper, float v_request,
                    bool remote_stale);

/* A fresh command was accepted: release the bumper latch. */
void  safety_clear_latches(safety_t *s);
