/*
 * Physical parameters of the simulated ELEGOO Smart Robot Car V4.0 and its
 * sensors. These are "the truth" the simulator uses; the firmware has its
 * own beliefs in car_config.h. Every default here is a nominal/spec value
 * to be replaced by measurements on the real car (docs/feasibility.md).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    /* ---- body -------------------------------------------------------- */
    float length_m;          /* 0.263                                    */
    float width_m;           /* 0.145                                    */
    float mass_kg;           /* 1.1 (informational; dynamics use tau/decel) */
    float wheel_d_m;         /* 0.065                                    */
    float track_eff_m;       /* effective skid-steer track (slip widens it) */

    /* ---- drive train (4x TT 1:48, two per side) ---------------------- */
    float v_max;             /* m/s at duty 1.0 (200 rpm * pi * 65 mm)    */
    float tau_s;             /* first-order motor time constant           */
    float brake_decel;       /* max deceleration when slowing (m/s^2)     */
    float mismatch;          /* right/left gain difference, e.g. 0.1 = 10% */
    float deadband;          /* |duty| below this does not move the wheels */

    /* ---- HC-SR04 on SG90 pan servo ----------------------------------- */
    float us_x_m;            /* sensor position ahead of body centre      */
    float us_cone_deg;       /* full beam angle (15)                      */
    int   us_rays;           /* rays cast across the cone (7)             */
    float us_min_m, us_max_m;/* 0.02 .. 4.0                               */
    float us_noise_m;        /* uniform +/- noise (0.01)                  */
    float us_min_period_s;   /* re-trigger faster than this is ignored    */
    float us_latency_s;      /* trigger -> echo rising edge (~0.5 ms)     */
    bool  us_thin_miss;      /* realism: miss thin targets far away       */
    float us_thin_diam_m;    /* "thin" = diameter below this (0.03)       */
    float us_thin_range_m;   /* ... and further than this                 */
    bool  us_specular_miss;  /* realism: smooth surfaces at steep angles  */
    float us_specular_deg;   /* off-normal angle beyond which echo is lost */
    float servo_rate_dps;    /* SG90: ~0.1 s / 60 deg = 600 deg/s         */
    float servo_limit_deg;   /* +/- 90                                    */

    /* ---- gyro (MPU6050 yaw axis) ------------------------------------- */
    float gyro_noise_dps;    /* white noise, 1 sigma per sample           */
    float gyro_bias_dps;     /* constant zero-rate offset                 */
    float gyro_drift_dps_rts;/* bias random walk, deg/s per sqrt(s)       */

    /* ---- bumper ------------------------------------------------------ */
    float bumper_depth_m;    /* switch plate protrudes this far ahead     */

    /* ---- world ------------------------------------------------------- */
    float person_speed;      /* walking speed of the moving person (m/s)  */
    uint32_t seed;           /* deterministic noise                       */
} sim_params_t;

void sim_params_default(sim_params_t *p);
