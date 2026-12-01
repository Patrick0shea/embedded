/*
 * Shared types and configuration for the 2-axis stabilising gimbal.
 *
 * Everything here is hardware-independent: the same definitions are used
 * by the control logic (main.c) and by both HAL back-ends (hal_board.c on
 * real hardware, hal_sim.c for the software-in-the-loop build).
 */
#pragma once

#include <stdint.h>

/* ---- Timing ---------------------------------------------------------- */
#define CONTROL_HZ   200
#define CONTROL_DT   (1.0f / CONTROL_HZ)   /* seconds per control tick */

/* ---- Task priorities (higher number = more urgent) ------------------- */
#define PRIO_CONTROL 10   /* hard real-time stabilisation loop            */
#define PRIO_HOST     5   /* parses host commands off the UART            */
#define PRIO_TELEM    3   /* streams telemetry; must never preempt control */

/* ---- GPIO assignments (plain pin numbers; adjust for your wiring) ----- */
#define SCOPE_GPIO        4    /* toggled around the loop for timing evidence */
#define BUTTON_GPIO       0    /* on-board button: cycles mode (ISR)          */
#define SERVO_PITCH_GPIO  25
#define SERVO_ROLL_GPIO   26
#define IMU_I2C_SDA_GPIO  21
#define IMU_I2C_SCL_GPIO  22

/* ---- Mechanical limit ------------------------------------------------- */
#define SERVO_LIMIT_DEG   90.0f

/* ---- Operating modes -------------------------------------------------- */
typedef enum {
    GIMBAL_LEVEL = 0,   /* hold horizontal (setpoint 0)                 */
    GIMBAL_LOCK,        /* hold the angle captured when the mode is set  */
    GIMBAL_FOLLOW,      /* track slow motion, reject fast jitter         */
    GIMBAL_MODE_COUNT,
} gimbal_mode_t;

/* One inertial reading, already converted to engineering units. acc_* are
 * absolute tilt angles from the accelerometer; gyro_* are angular rates.
 * The control task fuses them in a complementary filter. */
typedef struct {
    float acc_pitch_deg;
    float acc_roll_deg;
    float gyro_pitch_dps;
    float gyro_roll_dps;
} imu_sample_t;

/* A commanded servo position for the two gimbal axes. */
typedef struct {
    float pitch_deg;
    float roll_deg;
} servo_cmd_t;

/* ---- Inter-task messages --------------------------------------------- */
typedef enum {
    CMD_CYCLE_MODE = 0,  /* advance to next mode (from the button ISR)   */
    CMD_SET_MODE,        /* set a specific mode (from the host)          */
    CMD_SET_PITCH,       /* change pitch setpoint (from the host)        */
    CMD_SET_ROLL,        /* change roll setpoint (from the host)         */
} cmd_type_t;

typedef struct {
    cmd_type_t    type;
    gimbal_mode_t mode;   /* used by CMD_SET_MODE                 */
    float         value;  /* used by CMD_SET_PITCH / CMD_SET_ROLL */
} command_t;

/* Status/data pushed from the control task out to the telemetry task. */
typedef struct {
    gimbal_mode_t mode;
    float pitch_angle_deg;   /* fused estimate           */
    float roll_angle_deg;
    float pitch_servo_deg;   /* command sent to actuator */
    float roll_servo_deg;
} telemetry_t;
