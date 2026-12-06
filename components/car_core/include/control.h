/*
 * Gyro heading-hold PID and the speed -> left/right duty mixer.
 *
 * Forward duty is pure feed-forward (speed / v_max): there are no wheel
 * encoders to close a speed loop. The heading PID produces a duty
 * *difference* u: left = d - u, right = d + u, so positive u turns left
 * (counter-clockwise). When the sum would saturate, forward duty is given
 * up first so steering authority is preserved.
 */
#pragma once

#include "car_config.h"
#include "car_types.h"

typedef struct {
    float integ;      /* integral of heading error (duty units after ki) */
} heading_ctl_t;

void ctl_init(heading_ctl_t *h);

/*
 * One control step.
 *   v_sp       forward speed set-point after the safety layer (m/s)
 *   yaw_sp     heading set-point (rad, same frame as yaw)
 *   yaw        current heading estimate (rad)
 *   yaw_rate   current bias-corrected yaw rate (rad/s)
 *   hold       true to hold heading; false = open-loop straight (u = 0)
 */
motor_cmd_t ctl_step(heading_ctl_t *h, const car_config_t *c,
                     float v_sp, float yaw_sp, float yaw, float yaw_rate,
                     bool hold, float dt);
