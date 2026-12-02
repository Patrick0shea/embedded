/*
 * Firmware tunables: what the car's software *believes* about the vehicle,
 * plus controller gains and safety settings.
 *
 * Deliberately separate from the simulator's physical parameters
 * (car_sim/sim_params.h): the simulation can make the real car differ from
 * these beliefs (e.g. weaker brakes than assumed) to test robustness.
 * Defaults are nominal ELEGOO Smart Robot Car V4.0 values; replace them
 * with measured ones (see docs/feasibility.md).
 */
#pragma once

#include <stdbool.h>

#define SWEEP_MAX 8

typedef struct {
    /* ---- timing ---------------------------------------------------- */
    float control_period_s;   /* control loop period                       */
    float ranging_period_s;   /* HC-SR04 trigger period (>= 60 ms)         */
    float echo_timeout_s;     /* listen window: give up on the echo after
                                 this (15 ms ~ 2.5 m). Short, so the servo
                                 has most of the period to move           */

    /* ---- vehicle model (beliefs) ------------------------------------- */
    float v_max;              /* speed at duty 1.0 (m/s)                   */
    float tau_motor_s;        /* first-order motor time constant           */
    float brake_decel;        /* braking deceleration we can rely on (m/s^2) */
    float half_width_m;       /* half the body width                       */
    float front_m;            /* body centre -> front bumper               */
    float sensor_x_m;         /* body centre -> ultrasonic sensor (forward) */
    float us_cone_half_rad;   /* half the ultrasonic beam angle            */
    float us_max_m;           /* longest valid range                       */

    /* ---- heading control --------------------------------------------- */
    bool  use_gyro;           /* false: open loop (equal duties)           */
    bool  gyro_calibrate;     /* measure gyro bias at start-up             */
    float calib_time_s;       /* stationary time for the bias estimate     */
    float kp;                 /* duty difference per rad of heading error  */
    float ki;                 /* ... per rad*s                             */
    float kd;                 /* ... per rad/s of yaw rate                 */
    float i_limit;            /* integrator clamp (duty)                   */
    float i_zone_rad;         /* integrate only when |error| below this    */
    float u_drive_max;        /* max duty difference while driving         */
    float u_turn_max;         /* max duty difference turning in place      */
    float v_reverse_max;      /* blind reversing speed limit (m/s)         */

    /* ---- safety ------------------------------------------------------ */
    bool  ebrake_enabled;     /* emergency brake on obstacles               */
    bool  governor_enabled;   /* cap speed so we can always stop in time    */
    float governor_factor;    /* governor keeps v below this x v_safe       */
    float margin_m;           /* stop this far short of obstacles           */
    float lateral_margin_m;   /* corridor = body half-width + this          */
    float range_memory_s;     /* forget obstacle readings older than this   */
    float cmd_timeout_s;      /* stale remote command -> stop               */

    /* ---- pan servo sweep (degrees, + = left) ------------------------- */
    int   sweep_n;            /* 1 = fixed forward                          */
    float sweep_deg[SWEEP_MAX];
    float servo_rate_dps;     /* believed SG90 slew rate (~600 deg/s)       */
} car_config_t;

/* Fill in nominal defaults (no sweep, gyro on and calibrated). */
void car_config_default(car_config_t *c);

/* Select a pan-servo sweep pattern:
 *   0  fixed forward
 *   1  0, +30, 0, -30
 *   2  0, +15, 0, -15
 *   3  0, +20, 0, -20 */
void car_config_sweep(car_config_t *c, int pattern);

/* Range the HC-SR04 can report inside the listen window (m). */
float car_config_listen_range(const car_config_t *c);

/* Reaction time t_react = forward revisit interval + echo flight time for
 * `dist_m` + control period. The forward revisit interval is the longest
 * gap between two readings that look straight ahead in the sweep pattern. */
float car_config_reaction_time(const car_config_t *c, float dist_m);
