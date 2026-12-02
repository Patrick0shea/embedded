/*
 * carsim — native simulation harness.
 *
 *   ./build/carsim square        phase-1 demo (same as the QEMU build)
 *
 * Further scenarios are added in sim/harness/scenarios.c.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fw_emu.h"
#include "sim_scenario.h"

static int run_square(void)
{
    sim_params_t p;
    sim_params_default(&p);
    static sim_world_t w;
    sim_init(&w, &p);

    nav_cmd_t mission;
    sim_scenario_square(&w, &mission);
    const float x0 = w.x, y0 = w.y;

    car_config_t cfg;
    car_config_default(&cfg);
    static fw_emu_t f;
    fw_init(&f, &w, &cfg);
    fw_send(&f, &mission, 0);

    /* record the pose when the square itself is finished (leg index 8) */
    float sq_x = NAN, sq_y = NAN, sq_yaw = NAN;
    int last_leg = -2;
    while (f.t_us < 60000000 && !app_status(&f.app)->mission_done) {
        fw_tick(&f);
        const car_status_t *s = app_status(&f.app);
        if (s->leg != last_leg) {
            printf("t=%6.2fs leg %d  true pose (%.3f, %.3f, %6.1f deg)  est yaw %6.1f\n",
                   f.t_us * 1e-6, s->leg, (double)w.x, (double)w.y,
                   (double)w.yaw * 57.29578, (double)s->yaw * 57.29578);
            if (s->leg == 8) { sq_x = w.x; sq_y = w.y; sq_yaw = w.yaw; }
            last_leg = s->leg;
        }
    }
    const car_status_t *s = app_status(&f.app);
    const float gap = sim_front_gap(&w);
    printf("\nsquare closure error: %.3f m, heading error %.1f deg\n",
           (double)hypotf(sq_x - x0, sq_y - y0),
           (double)(sq_yaw - 2.0f * (float)M_PI) * 57.29578);
    printf("stopped %.3f m from the wall (front gap), collisions=%u, ebrakes=%u, "
           "max detect->brake %.1f ms, reason=%d, t=%.1f s\n",
           (double)gap, w.collisions, s->ebrakes, s->max_brake_latency_us / 1000.0,
           s->reason, f.t_us * 1e-6);
    const bool ok = w.collisions == 0 && gap >= 0.05f && s->mission_done;
    printf("RESULT: %s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

int main(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "square") == 0)
        return run_square();
    fprintf(stderr, "usage: %s square\n", argv[0]);
    return 2;
}
