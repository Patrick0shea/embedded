/*
 * Native single-run driver. See runner.h.
 */
#include "runner.h"

#include <math.h>
#include <stdio.h>

#include "fw_emu.h"

#define R2D 57.29578

static void trace_header(FILE *f)
{
    fprintf(f, "t,x,y,yaw_deg,v_true,v_est,yaw_est_deg,yaw_sp_deg,free_m,stop_m,"
               "gap_true,reason,nav_mode,duty_l,duty_r,pan_deg,collisions,bumper,ebrakes\n");
}

static void trace_row(FILE *f, const sim_world_t *w, const car_status_t *s)
{
    const float gap = sim_front_gap(w);
    fprintf(f, "%.3f,%.4f,%.4f,%.2f,%.4f,%.4f,%.2f,%.2f,%.4f,%.4f,%.4f,%d,%d,%.3f,%.3f,%.1f,%u,%u,%u\n",
            w->t_us * 1e-6, (double)w->x, (double)w->y, (double)w->yaw * R2D,
            0.5 * (double)(w->vl + w->vr), (double)s->v_est,
            (double)s->yaw * R2D, (double)s->yaw_sp * R2D,
            (double)s->free_m, (double)s->stop_m, isinf(gap) ? 9.0 : (double)gap,
            (int)s->reason, s->nav_mode, (double)s->out.left, (double)s->out.right,
            (double)w->pan_deg, (unsigned)w->collisions, (unsigned)w->bumper,
            (unsigned)s->ebrakes);
}

void run_scenario(const scn_params_t *p, const run_opts_t *o,
                  scn_result_t *r, char *line, size_t n)
{
    sim_params_t phys;
    sim_params_default(&phys);
    car_config_t cfg;
    car_config_default(&cfg);
    scn_configure(p, &phys, &cfg);

    static sim_world_t w;          /* big: keep off the stack */
    static scn_t       s;
    static fw_emu_t    f;
    sim_init(&w, &phys);
    scn_build(&s, p, &cfg, &w);
    fw_init(&f, &w, &cfg);

    FILE *tr = NULL;
    if (o && o->trace_path) {
        tr = fopen(o->trace_path, "w");
        if (tr)
            trace_header(tr);
    }
    const int64_t every = (int64_t)((o && o->trace_every_ms > 0 ? o->trace_every_ms : 20) * 1000);
    const int64_t delay = o ? o->cmd_delay_us : 0;
    int64_t next_trace = 0;

    for (;;) {
        nav_cmd_t c;
        while (scn_next_command(&s, f.t_us, &c))
            fw_send(&f, &c, f.t_us + delay);

        fw_tick(&f);
        if (f.us_fired)
            scn_observe_us(&s, &f.last_us);
        scn_observe(&s, &w);

        if (f.ctl_ticked) {
            const car_status_t *st = app_status(&f.app);
            scn_observe_status(&s, &w, st);
            if (tr && w.t_us >= next_trace) {
                trace_row(tr, &w, st);
                next_trace += every;
            }
            if (scn_finished(&s, &w, st))
                break;
        }
    }

    const car_status_t *st = app_status(&f.app);
    if (tr) {
        trace_row(tr, &w, st);
        fclose(tr);
    }
    scn_result(&s, &w, st, r);
    if (line)
        scn_format(&s, r, line, n);
}
