/*
 * The whole control-task logic as one plain-C object.
 *
 * The FreeRTOS control task (main/main.c) and the native simulation
 * harness (sim/) both drive exactly this code; they differ only in where
 * time, sensor values and queued messages come from. Per tick:
 *
 *   gyro -> heading estimate -> navigator set-point -> safety limit ->
 *   heading PID + mixer -> motor duties -> speed/position model
 *
 * During start-up (gyro_calibrate) the motors are held stopped while the
 * gyro bias is averaged.
 */
#pragma once

#include "car_config.h"
#include "car_types.h"
#include "control.h"
#include "estimator.h"
#include "navigator.h"
#include "safety.h"

typedef enum {
    APP_CALIBRATING = 0,
    APP_RUNNING,
} app_phase_t;

typedef struct {
    car_config_t  cfg;
    estimator_t   est;
    heading_ctl_t ctl;
    safety_t      safety;
    navigator_t   nav;
    app_phase_t   phase;
    bool          started;
    int64_t       t_start_us;
    int64_t       t_last_us;
    car_status_t  st;
} car_app_t;

void app_init(car_app_t *a, const car_config_t *cfg);

/* A ranging result arrived (from the ranging task's queue). */
void app_on_range(car_app_t *a, const range_reading_t *r, int64_t now_us);

/* A command arrived (from the command queue). */
void app_on_command(car_app_t *a, const nav_cmd_t *cmd, int64_t now_us);

/* One control period. gyro in deg/s (raw, as the HAL gives it), bumper is
 * the switch bit-mask. Returns the motor duties to apply. */
motor_cmd_t app_control_step(car_app_t *a, int64_t now_us,
                             float gyro_dps, uint8_t bumper);

/* Latest status snapshot (updated by app_control_step). */
const car_status_t *app_status(const car_app_t *a);
