/*
 * Native, deterministic stand-in for the FreeRTOS firmware.
 *
 * It calls exactly the same plain-C logic as main/main.c (car_app.c for
 * the control task, ranger.c for the ranging task) against the same
 * physics as hal_sim.c (sim_world.c), but schedules everything on a 1 ms
 * simulated clock instead of real tasks, so thousands of runs take
 * seconds. The schedule mirrors the firmware:
 *
 *   control task   every control_period: drain queued range readings and
 *                  commands, app_control_step(), motors <- result
 *   ranging task   every ranging_period: trigger at the current pan angle;
 *                  the reading is queued when the echo's falling edge
 *                  arrives (or after echo_timeout); then the servo is sent
 *                  to the next sweep angle
 *   command input  commands are delivered at a caller-chosen time, which
 *                  is how link latency is modelled
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "car_app.h"
#include "ranger.h"
#include "sim_world.h"

#define FW_CMDQ_LEN 256

typedef struct {
    int64_t   at_us;
    nav_cmd_t cmd;
} fw_pending_cmd_t;

typedef struct {
    sim_world_t *w;
    car_app_t    app;
    ranger_t     ranger;

    int64_t t_us;
    int64_t next_ctl_us;
    int64_t next_range_us;

    /* ranging in flight */
    bool            range_busy;
    int64_t         range_done_us;   /* falling edge / timeout time        */
    range_reading_t range_result;
    bool            range_ready;     /* queued for the control task        */
    range_reading_t range_q[4];
    int             range_qn;
    sim_us_info_t   last_us;         /* ground truth of the last shot      */
    bool            us_fired;        /* a shot was fired in the last tick  */

    /* commands in flight (unsorted; delivered when at_us <= now) */
    fw_pending_cmd_t cmdq[FW_CMDQ_LEN];
    int              cmdq_n;
    uint32_t         cmds_dropped;

    motor_cmd_t out;
    bool        ctl_ticked;          /* a control step ran in the last tick */
} fw_emu_t;

void fw_init(fw_emu_t *f, sim_world_t *w, const car_config_t *cfg);

/* Queue a command for delivery to the control task at `deliver_at_us`. */
void fw_send(fw_emu_t *f, const nav_cmd_t *cmd, int64_t deliver_at_us);

/* Advance the world and the firmware by 1 ms. */
void fw_tick(fw_emu_t *f);

/* Convenience: tick until t >= t_end_us or stop() returns true (checked
 * after every control step; may be NULL). */
void fw_run(fw_emu_t *f, int64_t t_end_us,
            bool (*stop)(fw_emu_t *f, void *ctx), void *ctx);
