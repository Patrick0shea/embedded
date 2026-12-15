/*
 * Hardware abstraction layer for the ELEGOO Smart Robot Car V4.0.
 *
 * The firmware (main.c) talks to the car only through these functions;
 * hal_board.c implements them for the FireBeetle ESP32 wired into the car's
 * shield (H-bridge PWM, HC-SR04 with an echo ISR, MPU6050 or QMI8658C gyro
 * over I2C, SG90 pan servo, bumper switches). Wiring: docs/hardware.org.
 *
 * Units at this boundary are those of the real devices: PWM duty, deg/s
 * from the gyro, microsecond echo-edge time stamps, servo degrees.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Bring up all peripherals. (Named hal_board_init, not hal_init, to avoid a
 * symbol clash with the WiFi driver's internal hal_init in libpp.a.) */
void hal_board_init(void);

/* ---- drive motors ------------------------------------------------------ */
/* Signed duty per side, -1..+1 (positive = forward). 0 = short brake. */
void hal_motor_set(float left, float right);

/* ---- HC-SR04 ultrasonic -------------------------------------------------- */
/* Called in interrupt context on every edge of the echo pin with the new
 * pin level and an esp_timer time stamp. Must be IRAM_ATTR and use only
 * FromISR APIs. */
typedef void (*hal_echo_isr_t)(int level, int64_t t_us, void *arg);

void hal_ultrasonic_init(hal_echo_isr_t isr, void *arg);
/* Send the 10 us trigger pulse. The echo edges arrive via the ISR. Do not
 * trigger more often than every 60 ms. */
void hal_ultrasonic_trigger(void);

/* ---- gyro ----------------------------------------------------------------- */
/* Yaw rate in deg/s (counter-clockwise positive), uncalibrated: the bias is
 * removed by the firmware (estimator.c). */
float hal_gyro_yaw_dps(void);

/* ---- pan servo ------------------------------------------------------------- */
/* Command the ultrasonic pan servo, degrees, + = left, limited to +/-90. */
void hal_pan_set_deg(float deg);

/* ---- bumper ---------------------------------------------------------------- */
#define HAL_BUMPER_LEFT  0x1
#define HAL_BUMPER_RIGHT 0x2

/* Called in interrupt context when a bumper switch closes. */
typedef void (*hal_bumper_isr_t)(void *arg);

void    hal_bumper_init(hal_bumper_isr_t isr, void *arg);
uint8_t hal_bumper_read(void);   /* HAL_BUMPER_* bit-mask */

/* ---- diagnostics -------------------------------------------------------- */
/* Battery pack voltage (V), from the shield's divider on the old UNO A3;
 * NAN if not available. */
float hal_battery_volts(void);

/* Which gyro was found at start-up, e.g. "MPU6050 @0x68", or "none". */
const char *hal_imu_name(void);

/* True if a gyro was found at start-up (see CAR_HAS_GYRO in hal_board.c). */
bool hal_gyro_present(void);

