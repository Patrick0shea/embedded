/*
 * Hardware abstraction layer for the ELEGOO Smart Robot Car V4.0.
 *
 * The firmware (main.c) talks to the car only through these functions, so
 * identical code runs against either back-end, chosen at build time in
 * main/CMakeLists.txt:
 *
 *   hal_board.c  the real car: H-bridge PWM, HC-SR04 with an echo ISR,
 *                MPU6050 gyro over I2C, SG90 pan servo, bumper switches
 *                (pins are placeholders - TODO)
 *   hal_sim.c    the simulated car: components/car_sim physics + sensor
 *                models, running inside the firmware under QEMU
 *
 *   idf.py build                -> board
 *   idf.py -DCAR_SIM=1 build    -> simulation
 *
 * Units at this boundary are those of the real devices: PWM duty, deg/s
 * from the gyro, microsecond echo-edge time stamps, servo degrees.
 */
#pragma once

#include <stdint.h>

/* Bring up all peripherals (or the simulated world). */
void hal_init(void);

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

#ifdef CAR_SIM
/* ---- simulation only --------------------------------------------------- */
#include "sim_world.h"

/* Configure the simulated world (call before hal_init()). The callback
 * builds the room and places the car. */
void hal_sim_setup(void (*build)(sim_world_t *w, void *ctx), void *ctx);

/* Print a ground-truth line (pose, gap to the obstacle ahead, collisions)
 * tagged with `event`. Returns the collision count so far; the true gap
 * between the front bumper and the obstacle ahead goes to *front_gap
 * (if not NULL). */
int  hal_sim_report(const char *event, float *front_gap);
#endif
