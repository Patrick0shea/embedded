/*
 * Hardware abstraction layer for the gimbal.
 *
 * main.c talks only to these three functions, so the identical control
 * code runs against either back-end, chosen at build time in
 * CMakeLists.txt:
 *
 *   hal_board.c  real hardware: MPU6050 over I2C + two servos on LEDC PWM
 *   hal_sim.c    software-in-the-loop physics model (no peripherals), so
 *                the whole loop closes in computation and runs under QEMU
 *
 * Build the simulation with:  idf.py -DGIMBAL_SIM=1 build
 * Build for the board with:   idf.py build
 */
#pragma once

#include "gimbal.h"

/* Bring up the sensor and actuator (no-op in simulation). */
void hal_init(void);

/* Read one inertial sample. */
void hal_imu_read(imu_sample_t *out);

/* Drive the two servos to the commanded angles. */
void hal_servo_write(const servo_cmd_t *cmd);
