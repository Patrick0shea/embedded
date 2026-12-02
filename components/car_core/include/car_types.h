/*
 * Shared plain-C types for the robot-car firmware logic.
 *
 * This component (car_core) has NO ESP-IDF or FreeRTOS dependencies: it is
 * compiled into the firmware by ESP-IDF and, unchanged, into the native
 * simulation harness in sim/ with the host gcc. Everything is in SI units
 * (metres, seconds, radians) unless a name says otherwise; time stamps are
 * int64 microseconds from an arbitrary epoch (esp_timer_get_time() on the
 * target, simulated time natively).
 *
 * Frame conventions: x forward, y left, yaw counter-clockwise positive.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG2RAD(d) ((d) * (float)(M_PI / 180.0))
#define RAD2DEG(r) ((r) * (float)(180.0 / M_PI))

/* Signed PWM duty for each side of the skid-steer drive, -1..+1.
 * 0 means "short brake" (both H-bridge low-side switches on). */
typedef struct {
    float left;
    float right;
} motor_cmd_t;

/* One completed HC-SR04 measurement, as produced by the ranging task. */
typedef struct {
    int64_t t_us;      /* time the trigger pulse was sent                    */
    float   pan_rad;   /* servo pan angle the reading was taken at (+ left)  */
    float   dist_m;    /* distance from the sensor; meaningful if echo       */
    bool    echo;      /* false: nothing in range, a miss, or a timeout      */
    uint32_t echo_us;  /* raw echo pulse width (0 on timeout)                */
} range_reading_t;

/* How a drive command's heading field is interpreted. */
typedef enum {
    HEADING_ABS = 0,   /* absolute heading in the car's gyro frame           */
    HEADING_REL,       /* relative to the car's heading when the command lands */
} heading_mode_t;

typedef enum {
    NAV_CMD_STOP = 0,     /* stop and hold                                   */
    NAV_CMD_DRIVE,        /* remote drive: speed + heading (streamed)        */
    NAV_CMD_MISSION_SQUARE, /* scripted demo: square, then drive to a wall   */
    NAV_CMD_DRIVE_STRAIGHT, /* scripted: drive `value` metres straight       */
    NAV_CMD_DRIVE_UNTIL_BLOCKED, /* scripted: drive until safety stops us    */
} nav_cmd_type_t;

/* A command for the navigator. Arrives from the host link (later: the
 * laptop), from the console, or in simulation from the synthetic planner —
 * always through the same command queue. */
typedef struct {
    nav_cmd_type_t type;
    heading_mode_t mode;     /* NAV_CMD_DRIVE only                           */
    float    speed;          /* m/s                                          */
    float    heading;        /* rad; see mode                                */
    float    value;          /* mission parameter (e.g. side length, metres) */
    uint32_t seq;            /* sender's sequence number                     */
    int64_t  t_sent_us;      /* sender time stamp (for latency statistics)   */
} nav_cmd_t;

/* Why the safety layer is limiting motion (highest priority first). */
typedef enum {
    SAFE_OK = 0,        /* no limit active                                   */
    SAFE_GOVERNED,      /* speed reduced by the obstacle-distance governor   */
    SAFE_EBRAKE,        /* emergency brake: obstacle inside stopping distance */
    SAFE_STALE_CMD,     /* remote commands stopped arriving                  */
    SAFE_BUMPER,        /* a bumper switch closed: instant stop              */
    SAFE_CALIBRATING,   /* gyro bias calibration: must stay still            */
} safety_reason_t;

/* Snapshot of the controller for telemetry and for the simulation logs. */
typedef struct {
    int64_t t_us;
    int     nav_mode;        /* navigator_mode_t                             */
    int     leg;             /* current mission leg, -1 if none              */
    bool    mission_done;
    float   v_request;       /* speed asked for by the navigator (m/s)       */
    float   v_allowed;       /* after the safety layer (m/s)                 */
    float   v_est;           /* model-based speed estimate (m/s)             */
    float   yaw;             /* gyro-integrated heading (rad, unwrapped)     */
    float   yaw_sp;          /* heading set-point (rad)                      */
    float   yaw_rate;        /* bias-corrected yaw rate (rad/s)              */
    float   gyro_bias;       /* calibrated bias (rad/s)                      */
    float   free_m;          /* free distance ahead in the car's corridor    */
    float   stop_m;          /* current stopping distance d_stop(v_est)      */
    safety_reason_t reason;
    motor_cmd_t out;
    uint32_t ebrakes;        /* number of emergency-brake events             */
    int64_t  last_brake_latency_us; /* trigger of the reading -> brake cmd   */
    int64_t  max_brake_latency_us;
    uint32_t last_seq;       /* last remote command applied                  */
} car_status_t;
