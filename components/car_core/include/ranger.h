/*
 * HC-SR04 ranging logic: pan-servo sweep schedule and echo-pulse
 * conversion. Owned by the ranging task (or the native harness), which
 * does the actual triggering and pulse timing.
 *
 * Cycle per ranging period (>= 60 ms, the HC-SR04 minimum):
 *   pan = ranger_pan_deg()      servo was sent here one period ago
 *   trigger, time the echo pulse (echo ISR)
 *   ranger_reading(...)         -> queue to the control task
 *   ranger_advance(); send the servo to the next pan angle; it has a
 *   whole period to settle (SG90 ~0.1 s / 60 deg, so 30 deg ~ 50 ms).
 */
#pragma once

#include "car_config.h"
#include "car_types.h"

#define SPEED_OF_SOUND_MPS 343.0f

typedef struct {
    const car_config_t *cfg;
    int idx;                      /* index into cfg->sweep_deg */
} ranger_t;

void  ranger_init(ranger_t *r, const car_config_t *cfg);
float ranger_pan_deg(const ranger_t *r);   /* angle of the current reading */
void  ranger_advance(ranger_t *r);          /* step the sweep pattern       */

/* Echo pulse width (us) -> metres: d = width * c / 2. */
float ranger_echo_to_m(uint32_t echo_us);

/* Package one measurement. echo_us == 0 means the echo never came. */
range_reading_t ranger_reading(const ranger_t *r, int64_t t_trig_us,
                               uint32_t echo_us);
