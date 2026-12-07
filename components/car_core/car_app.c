/*
 * Control-task logic shared by the firmware and the native harness.
 * See car_app.h.
 */
#include "car_app.h"

#include <math.h>
#include <string.h>

void app_init(car_app_t *a, const car_config_t *cfg)
{
    memset(a, 0, sizeof *a);
    a->cfg = *cfg;
    est_init(&a->est);
    ctl_init(&a->ctl);
    safety_init(&a->safety);
    nav_init(&a->nav);
    a->phase = cfg->gyro_calibrate ? APP_CALIBRATING : APP_RUNNING;
}

void app_on_range(car_app_t *a, const range_reading_t *r, int64_t now_us)
{
    safety_on_range(&a->safety, &a->cfg, &a->est, r, now_us);
}

void app_on_command(car_app_t *a, const nav_cmd_t *cmd, int64_t now_us)
{
    nav_command(&a->nav, cmd, &a->est, now_us);
    if (cmd->type == NAV_CMD_STOP)
        safety_clear_latches(&a->safety);
}

motor_cmd_t app_control_step(car_app_t *a, int64_t now_us,
                             float gyro_dps, uint8_t bumper)
{
    const car_config_t *c = &a->cfg;
    if (!a->started) {
        a->started    = true;
        a->t_start_us = now_us;
        a->t_last_us  = now_us - (int64_t)(c->control_period_s * 1e6f);
    }

    /* real elapsed time, clamped so a stall cannot blow up the integrators */
    float dt = (float)(now_us - a->t_last_us) * 1e-6f;
    if (dt <= 0.0f || dt > 5.0f * c->control_period_s)
        dt = c->control_period_s;
    a->t_last_us = now_us;

    const float raw = c->use_gyro ? DEG2RAD(gyro_dps) : 0.0f;
    motor_cmd_t out = { 0.0f, 0.0f };

    if (a->phase == APP_CALIBRATING) {
        est_calib_sample(&a->est, raw);
        if (now_us - a->t_start_us >= (int64_t)(c->calib_time_s * 1e6f)) {
            est_calib_finish(&a->est);
            a->phase = APP_RUNNING;
        }
        a->safety.reason = SAFE_CALIBRATING;
    } else {
        est_gyro_update(&a->est, raw, dt);

        nav_step(&a->nav, c, &a->est, a->safety.reason, a->safety.v_allowed, now_us);
        const float v = safety_update(&a->safety, c, &a->est, now_us, bumper,
                                      a->nav.v_sp,
                                      nav_remote_stale(&a->nav, c, now_us));

        const safety_reason_t r = a->safety.reason;
        if (r == SAFE_EBRAKE || r == SAFE_BUMPER || r == SAFE_STALE_CMD) {
            out = (motor_cmd_t){ 0.0f, 0.0f };      /* hard brake */
            ctl_init(&a->ctl);
        } else {
            out = ctl_step(&a->ctl, c, v, a->nav.yaw_sp, a->est.yaw,
                           a->est.yaw_rate, a->nav.hold, dt);
        }
    }

    est_motion_update(&a->est, c, &out, dt);

    /* status snapshot for telemetry / logging */
    car_status_t *s = &a->st;
    s->t_us        = now_us;
    s->nav_mode    = (int)a->nav.mode;
    s->leg         = a->nav.mode == NAV_MISSION ? a->nav.leg : -1;
    s->mission_done = a->nav.done;
    s->v_request   = a->nav.v_sp;
    s->v_allowed   = a->safety.v_allowed;
    s->v_est       = a->est.v;
    s->yaw         = a->est.yaw;
    s->yaw_sp      = a->nav.yaw_sp;
    s->yaw_rate    = a->est.yaw_rate;
    s->gyro_bias   = a->est.bias;
    s->free_m      = a->safety.free_m;
    s->stop_m      = a->safety.stop_m;
    s->reason      = a->safety.reason;
    s->out         = out;
    s->ebrakes     = a->safety.ebrakes;
    s->last_brake_latency_us = a->safety.last_latency_us;
    s->max_brake_latency_us  = a->safety.max_latency_us;
    s->last_seq    = a->nav.last_seq;
    return out;
}

const car_status_t *app_status(const car_app_t *a)
{
    return &a->st;
}
