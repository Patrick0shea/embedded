/*
 * State estimation without wheel encoders (the V4.0 has none).
 *
 *  - Heading: integrate the bias-corrected gyro yaw rate. The bias is
 *    measured at start-up by averaging while the car is stationary.
 *  - Speed: a first-order model of the motors driven by the commanded
 *    duty, using the firmware's beliefs (v_max, tau, brake_decel).
 *  - Position: dead reckoning from speed + heading. Only used to keep
 *    recent ultrasonic obstacle points aligned with the moving car over a
 *    fraction of a second, so its long-term drift does not matter.
 */
#pragma once

#include "car_config.h"
#include "car_types.h"

typedef struct {
    /* gyro */
    float  bias;          /* rad/s                                        */
    double calib_sum;     /* accumulator for the bias estimate            */
    int    calib_n;
    float  yaw;           /* rad, unwrapped                               */
    float  yaw_rate;      /* rad/s, bias-corrected                        */
    /* motion model */
    float  v;             /* m/s, estimated forward speed                 */
    float  x, y;          /* m, dead-reckoned position                    */
    float  dist;          /* m, total |distance| travelled                */
} estimator_t;

void  est_init(estimator_t *e);

/* Bias calibration: feed raw gyro samples while stationary, then finish. */
void  est_calib_sample(estimator_t *e, float raw_rate);
void  est_calib_finish(estimator_t *e);

/* Integrate one raw gyro sample (rad/s) over dt; returns corrected rate. */
float est_gyro_update(estimator_t *e, float raw_rate, float dt);

/* Advance the speed model with the duties just sent to the motors. */
void  est_motion_update(estimator_t *e, const car_config_t *c,
                        const motor_cmd_t *out, float dt);

/* Wrap an angle to (-pi, pi]. */
float wrap_pi(float a);
