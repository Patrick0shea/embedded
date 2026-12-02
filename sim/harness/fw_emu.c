/*
 * Deterministic firmware emulation on a 1 ms clock. See fw_emu.h.
 */
#include "fw_emu.h"

#include <string.h>

#define TICK_US 1000

void fw_init(fw_emu_t *f, sim_world_t *w, const car_config_t *cfg)
{
    memset(f, 0, sizeof *f);
    f->w = w;
    app_init(&f->app, cfg);
    /* the ranger keeps a pointer to the app's (stable) copy of the config */
    ranger_init(&f->ranger, &f->app.cfg);
    f->t_us          = w->t_us;
    f->next_ctl_us   = f->t_us;
    f->next_range_us = f->t_us;
    sim_set_pan(w, ranger_target_deg(&f->ranger));
}

void fw_send(fw_emu_t *f, const nav_cmd_t *cmd, int64_t deliver_at_us)
{
    if (f->cmdq_n >= FW_CMDQ_LEN) {
        f->cmds_dropped++;
        return;
    }
    f->cmdq[f->cmdq_n++] = (fw_pending_cmd_t){ .at_us = deliver_at_us, .cmd = *cmd };
}

/* Ranging task: one HC-SR04 cycle. */
static void ranging(fw_emu_t *f)
{
    const car_config_t *c = &f->app.cfg;

    f->us_fired = false;
    if (!f->range_busy && f->t_us >= f->next_range_us) {
        f->next_range_us += (int64_t)(c->ranging_period_s * 1e6f + 0.5f);
        const uint32_t echo = sim_ultrasonic(f->w, &f->last_us);
        f->us_fired   = true;
        f->range_busy = true;
        if (echo == 0 || (float)echo * 1e-6f > c->echo_timeout_s) {
            /* ignored trigger or pulse longer than we wait: timeout */
            f->range_done_us = f->t_us + (int64_t)(c->echo_timeout_s * 1e6f);
            f->range_result  = ranger_reading(&f->ranger, f->t_us, 0);
        } else {
            f->range_done_us = f->t_us + (int64_t)(f->w->p.us_latency_s * 1e6f) + echo;
            f->range_result  = ranger_reading(&f->ranger, f->t_us, echo);
        }
    }

    if (f->range_busy && f->t_us >= f->range_done_us) {
        f->range_busy = false;
        if (f->range_qn < 4)                       /* xQueueSend, no wait */
            f->range_q[f->range_qn++] = f->range_result;
        ranger_advance(&f->ranger, f->t_us);
        sim_set_pan(f->w, ranger_target_deg(&f->ranger));
    }
}

/* Control task: one period. */
static void control(fw_emu_t *f)
{
    const car_config_t *c = &f->app.cfg;
    f->ctl_ticked = false;
    if (f->t_us < f->next_ctl_us)
        return;
    f->next_ctl_us += (int64_t)(c->control_period_s * 1e6f + 0.5f);

    for (int i = 0; i < f->range_qn; i++)
        app_on_range(&f->app, &f->range_q[i], f->t_us);
    f->range_qn = 0;

    /* deliver due commands in time order (stable for equal times) */
    for (;;) {
        int best = -1;
        for (int i = 0; i < f->cmdq_n; i++)
            if (f->cmdq[i].at_us <= f->t_us &&
                (best < 0 || f->cmdq[i].at_us < f->cmdq[best].at_us))
                best = i;
        if (best < 0)
            break;
        app_on_command(&f->app, &f->cmdq[best].cmd, f->t_us);
        f->cmdq[best] = f->cmdq[--f->cmdq_n];
    }

    f->out = app_control_step(&f->app, f->t_us, sim_gyro_dps(f->w), sim_bumper(f->w));
    sim_set_motors(f->w, f->out.left, f->out.right);
    f->ctl_ticked = true;
}

void fw_tick(fw_emu_t *f)
{
    ranging(f);
    control(f);
    sim_step(f->w, TICK_US * 1e-6f);
    f->t_us += TICK_US;
}

void fw_run(fw_emu_t *f, int64_t t_end_us,
            bool (*stop)(fw_emu_t *f, void *ctx), void *ctx)
{
    while (f->t_us < t_end_us) {
        fw_tick(f);
        if (stop && f->ctl_ticked && stop(f, ctx))
            break;
    }
}
