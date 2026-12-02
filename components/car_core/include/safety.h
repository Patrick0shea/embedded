/*
 * Safety layer: decides how fast the car is *allowed* to go.
 *
 * Inputs every control tick: the latest ultrasonic readings (kept per pan
 * angle in a short obstacle memory, motion-compensated with dead
 * reckoning), the estimated speed, the bumper switches and the age of the
 * last remote command. Rules, highest priority first:
 *
 *   bumper       a switch closed -> instant stop, latched until a new command
 *   stale cmd    remote mode and no command for cmd_timeout_s -> stop
 *   e-brake      free distance < d_stop(v) -> brake, latched until stopped
 *                d_stop(v) = v * t_react + v^2 / (2 a) + margin
 *                t_react   = forward revisit interval + echo time + control period
 *   governor     cap speed at governor_factor * v_safe(free), where v_safe
 *                is the speed whose d_stop equals the free distance.
 */
#pragma once

#include "car_config.h"
#include "car_types.h"
#include "estimator.h"

#define SAFETY_BINS 37            /* pan -90..+90 deg in 5 deg bins */

typedef struct {
    bool    valid;
    bool    echo;
    int64_t t_us;                 /* trigger time                     */
    float   dist;                 /* m from the sensor                */
    float   pan;                  /* rad                              */
    float   ox, oy, oyaw;         /* dead-reckoned pose at t_us       */
} range_slot_t;

typedef struct {
    range_slot_t slot[SAFETY_BINS];
    bool     ebrake;              /* latched emergency brake          */
    bool     bumped;              /* latched bumper stop              */
    float    free_m;              /* free distance ahead (m)          */
    int64_t  free_t_us;           /* trigger time of the limiting reading */
    float    stop_m;              /* d_stop at the current speed      */
    float    v_allowed;
    safety_reason_t reason;
    uint32_t ebrakes;
    int64_t  last_latency_us;     /* detect (trigger) -> brake command */
    int64_t  max_latency_us;
} safety_t;

void  safety_init(safety_t *s);

/* Store a new reading. `now_us` is when it reached the control task: the
 * pose at trigger time is back-projected from the current estimate. */
void  safety_on_range(safety_t *s, const car_config_t *c,
                      const estimator_t *e, const range_reading_t *r,
                      int64_t now_us);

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
