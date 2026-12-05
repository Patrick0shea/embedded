/*
 * Heading-hold PID + mixer. See control.h.
 */
#include "control.h"

#include <math.h>

#include "estimator.h"

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

void ctl_init(heading_ctl_t *h)
{
    h->integ = 0.0f;
}

motor_cmd_t ctl_step(heading_ctl_t *h, const car_config_t *c,
                     float v_sp, float yaw_sp, float yaw, float yaw_rate,
                     bool hold, float dt)
{
    /* feed-forward forward duty */
    float d = v_sp / c->v_max;
    float u = 0.0f;

    if (hold && c->use_gyro) {
        const float err = wrap_pi(yaw_sp - yaw);
        const bool  turning_in_place = fabsf(v_sp) < 0.01f;

        /* Integrate only near the set-point (avoids wind-up on big turns)
         * and only while driving: in place, static friction would make
         * the integrator hunt. The integral cancels motor mismatch. */
        if (fabsf(err) < c->i_zone_rad && !turning_in_place)
            h->integ = clampf(h->integ + c->ki * err * dt, -c->i_limit, c->i_limit);

        u = c->kp * err + h->integ - c->kd * yaw_rate;

        if (turning_in_place) {
            /* small dead-band so a parked car does not twitch */
            if (fabsf(err) < DEG2RAD(1.5f) && fabsf(yaw_rate) < DEG2RAD(5.0f))
                u = 0.0f;
            u = clampf(u, -c->u_turn_max, c->u_turn_max);
        } else {
            u = clampf(u, -c->u_drive_max, c->u_drive_max);
        }
    }

    /* keep |d| + |u| <= 1 by giving up forward duty, not steering */
    const float room = 1.0f - fabsf(u);
    d = clampf(d, -room, room);

    return (motor_cmd_t){ .left = d - u, .right = d + u };
}
