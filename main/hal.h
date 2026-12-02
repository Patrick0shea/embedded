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

/* ---- diagnostics -------------------------------------------------------- */
/* Battery pack voltage (V), from the shield's divider on the old UNO A3;
 * NAN if not available. */
float hal_battery_volts(void);

/* Which gyro was found at start-up, e.g. "MPU6050 @0x68", or "none". */
const char *hal_imu_name(void);

#ifdef CAR_SIM
/* ---- simulation only --------------------------------------------------- */
/* The world, command stream and verdict come from the shared scenario
 * module (components/car_sim/sim_scenario.c), exactly as in the native
 * harness. */
#include <stdbool.h>
#include <stddef.h>

#include "car_config.h"
#include "sim_scenario.h"

/* Select the scenario (call before hal_init()). Adjusts the firmware
 * configuration *cfg the way the scenario requires. */
void hal_sim_setup(const scn_params_t *p, car_config_t *cfg);

/* The scenario's command source (stands in for the laptop link): returns
 * true and fills *cmd when a command is due now. */
bool hal_sim_next_command(nav_cmd_t *cmd);

/* Feed the firmware's status to the scenario monitor (every control tick). */
void hal_sim_observe(const car_status_t *st);

/* True exactly once, when the scenario has finished; *line gets the verdict. */
bool hal_sim_verdict(char *line, size_t n);

/* Print a ground-truth line tagged with `event`. Returns the collision
 * count; the true front gap goes to *front_gap (if not NULL). */
int  hal_sim_report(const char *event, float *front_gap);
#endif
