/*
 * Heading, speed and dead-reckoning estimates. See estimator.h.
 */
#include "estimator.h"

#include <math.h>

float wrap_pi(float a)
{
    if (!isfinite(a))
        return 0.0f;
    a = remainderf(a, 2.0f * (float)M_PI);
    if (a <= -(float)M_PI)
        a += 2.0f * (float)M_PI;
    return a;
}

void est_init(estimator_t *e)
{
    *e = (estimator_t){0};
}

void est_calib_sample(estimator_t *e, float raw_rate)
{
    e->calib_sum += (double)raw_rate;
    e->calib_n++;
}

void est_calib_finish(estimator_t *e)
{
    if (e->calib_n > 0)
        e->bias = (float)(e->calib_sum / e->calib_n);
}

float est_gyro_update(estimator_t *e, float raw_rate, float dt)
{
    e->yaw_rate = raw_rate - e->bias;
    e->yaw     += e->yaw_rate * dt;
    return e->yaw_rate;
}

void est_motion_update(estimator_t *e, const car_config_t *c,
                       const motor_cmd_t *out, float dt)
{
    /* Forward speed target is the mean of the two sides. */
    const float target = 0.5f * (out->left + out->right) * c->v_max;
    float dv = (target - e->v) / c->tau_motor_s * dt;

    /* Slowing down is limited by the braking deceleration we believe in. */
    const bool slowing = fabsf(target) < fabsf(e->v) || target * e->v < 0.0f;
    if (slowing) {
        const float lim = c->brake_decel * dt;
        if (dv >  lim) dv =  lim;
        if (dv < -lim) dv = -lim;
    }
    e->v += dv;

    e->x    += e->v * cosf(e->yaw) * dt;
    e->y    += e->v * sinf(e->yaw) * dt;
    e->dist += fabsf(e->v) * dt;
}
