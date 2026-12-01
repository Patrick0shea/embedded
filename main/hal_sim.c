/*
 * Software-in-the-loop HAL (compiled when GIMBAL_SIM is defined).
 *
 * Models a gimbal whose base is being disturbed. The "true" base tilt is a
 * pair of slow sinusoids plus a little deterministic noise. The IMU is
 * mounted on the stabilised platform, so it measures the *residual* angle:
 * the base disturbance minus whatever the servos have already countered.
 * As the controller drives the servos to cancel the disturbance, the
 * measured angle converges to the setpoint — the entire control loop
 * closes in software, with no peripherals, so it runs under QEMU.
 */
#include "hal.h"

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float    s_servo_pitch, s_servo_roll;   /* last actuator command (deg) */
static float    s_prev_pitch,  s_prev_roll;    /* for finite-difference gyro  */
static uint32_t s_tick;

/* Cheap deterministic pseudo-noise (~+/-0.2 deg) so the filter has work. */
static uint32_t s_lcg = 0x1234567u;
static float noise_deg(void)
{
    s_lcg = s_lcg * 1664525u + 1013904223u;
    return ((float)(s_lcg >> 8) / (float)(1u << 24) - 0.5f) * 0.4f;
}

void hal_init(void)
{
    /* nothing to bring up in simulation */
}

void hal_servo_write(const servo_cmd_t *cmd)
{
    s_servo_pitch = cmd->pitch_deg;
    s_servo_roll  = cmd->roll_deg;
}

void hal_imu_read(imu_sample_t *out)
{
    const float t = (float)s_tick * CONTROL_DT;
    s_tick++;

    /* base disturbance the gimbal is fighting */
    const float dist_pitch = 15.0f * sinf(2.0f * (float)M_PI * 0.20f * t);
    const float dist_roll  = 10.0f * sinf(2.0f * (float)M_PI * 0.13f * t);

    /* platform-frame residual that the sensor actually sees */
    const float meas_pitch = dist_pitch - s_servo_pitch + noise_deg();
    const float meas_roll  = dist_roll  - s_servo_roll  + noise_deg();

    out->acc_pitch_deg  = meas_pitch;
    out->acc_roll_deg   = meas_roll;
    out->gyro_pitch_dps = (meas_pitch - s_prev_pitch) / CONTROL_DT;
    out->gyro_roll_dps  = (meas_roll  - s_prev_roll)  / CONTROL_DT;

    s_prev_pitch = meas_pitch;
    s_prev_roll  = meas_roll;
}
