/*
 * HC-SR04 ranging logic: pan-servo sweep schedule and echo-pulse
 * conversion. Owned by the ranging task (or the native harness), which
 * does the actual triggering and pulse timing.
 *
 * Cycle per ranging period (>= 60 ms, the HC-SR04 minimum):
 *   trigger, time the echo pulse (echo ISR), at most echo_timeout_s
 *   ranger_reading(...)         -> queue to the control task
 *   ranger_advance(now)         -> send the servo to ranger_target_deg()
 *
 * The servo may not have arrived by the next trigger (SG90 ~0.1 s / 60
 * deg: a 30 deg step takes ~50 ms of the ~45 ms left after the listen
 * window), so the reading is tagged with the angle a slew-rate model says
 * the servo has actually reached at trigger time, not the commanded one.
 */
#pragma once

#include "car_config.h"
#include "car_types.h"

#define SPEED_OF_SOUND_MPS 343.0f

typedef struct {
    const car_config_t *cfg;
    int     idx;                  /* index into cfg->sweep_deg            */
    float   from_deg;             /* servo angle when last commanded       */
    int64_t t_cmd_us;             /* when it was commanded                 */
} ranger_t;

void  ranger_init(ranger_t *r, const car_config_t *cfg);
float ranger_target_deg(const ranger_t *r);            /* commanded angle  */
float ranger_pan_at(const ranger_t *r, int64_t t_us);  /* modelled actual  */
/* Step the sweep pattern; the caller then sends ranger_target_deg() to
 * the servo. */
void  ranger_advance(ranger_t *r, int64_t now_us);

/* Echo pulse width (us) -> metres: d = width * c / 2. */
float ranger_echo_to_m(uint32_t echo_us);

/* Package one measurement (triggered at t_trig_us). echo_us == 0 means
 * no echo within the listen window. */
range_reading_t ranger_reading(const ranger_t *r, int64_t t_trig_us,
                               uint32_t echo_us);
