/*
 * Parameter sweeps for scenarios a-d. Each sweep writes
 *   <out>/<name>_summary.csv     one row per run (parameters + results)
 *   <out>/<name>/<run>.csv       time-series trace (first seed of each
 *                                configuration by default; all with --traces all)
 * and prints a compact table. sim/plot.py turns the CSVs into figures.
 */
#include "sweeps.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "runner.h"

/* ---- output helpers ------------------------------------------------------ */

static void mkdirs(const char *path)
{
    char buf[512];
    snprintf(buf, sizeof buf, "%s", path);
    for (char *p = buf + 1; *p; p++) {
        if (*p == '/') {
            *p = '\0';
            mkdir(buf, 0755);
            *p = '/';
        }
    }
    if (mkdir(buf, 0755) != 0 && errno != EEXIST)
        perror(buf);
}

static void summary_header(FILE *f)
{
    fprintf(f, "scenario,v,brake,belief,sweep,gov,case,off,ahead,gyro,mm,bias,rate,seed,"
               "pass,timed_out,t_end,gap_final,gap_min,collisions,impact_speed,"
               "bumper_on_hit,bump_stop_ms,v_peak,lat_max,lat_final,head_err_deg,along,"
               "dist_after_cut,stop_after_cut_s,target_echoes,ebrakes,lat_fw_ms,lat_true_ms,trace\n");
}

static void summary_row(FILE *f, const scn_params_t *p, const scn_result_t *r,
                        const char *trace)
{
    fprintf(f, "%s,%.3f,%.2f,%.2f,%d,%d,%s,%.4f,%.3f,%d,%.3f,%.3f,%.1f,%u,"
               "%d,%d,%.3f,%.4f,%.4f,%u,%.4f,%d,%.1f,%.4f,%.4f,%.4f,%.2f,%.4f,"
               "%.4f,%.3f,%d,%u,%.2f,%.2f,%s\n",
            scn_name(p->id), (double)p->v, (double)p->brake, (double)p->belief,
            p->sweep, p->gov, scn_blind_name(p->kase), (double)p->off,
            (double)p->ahead, p->gyro,
            (double)p->mm, (double)p->bias, (double)p->rate, (unsigned)p->seed,
            r->pass, r->timed_out, (double)r->t_end_s,
            isinf(r->gap_final) ? 9.0 : (double)r->gap_final,
            isinf(r->gap_min) ? 9.0 : (double)r->gap_min,
            (unsigned)r->collisions, (double)r->impact_speed, r->bumper_on_hit,
            (double)r->bump_stop_ms, (double)r->v_peak, (double)r->lat_max,
            (double)r->lat_final, (double)r->head_err_deg, (double)r->along,
            (double)r->dist_after_cut, (double)r->stop_after_cut_s,
            r->target_echoes, (unsigned)r->ebrakes, (double)r->lat_fw_ms,
            (double)r->lat_true_ms, trace ? trace : "");
}

typedef struct {
    const sweep_opts_t *o;
    const char *name;
    FILE *summary;
    int   runs, passes;
} sweep_ctx_t;

static void sweep_begin(sweep_ctx_t *c, const sweep_opts_t *o, const char *name)
{
    char path[512];
    c->o = o; c->name = name; c->runs = c->passes = 0;
    snprintf(path, sizeof path, "%s/%s", o->out_dir, name);
    mkdirs(path);
    snprintf(path, sizeof path, "%s/%s_summary.csv", o->out_dir, name);
    c->summary = fopen(path, "w");
    if (!c->summary) { perror(path); return; }
    summary_header(c->summary);
    printf("\n=== %s sweep -> %s ===\n", name, path);
}

/* Run one point; `first_seed` decides whether a trace is written. */
static scn_result_t sweep_run(sweep_ctx_t *c, const scn_params_t *p, bool first_seed)
{
    char spec[128], trace[512] = "", line[320];
    scn_spec(p, spec, sizeof spec);
    for (char *q = spec; *q; q++)              /* spec -> file name */
        if (*q == ' ' || *q == '=') *q = '_';

    const bool want = c->o->traces == TRACES_ALL ||
                      (c->o->traces == TRACES_FIRST && first_seed);
    if (want)
        snprintf(trace, sizeof trace, "%s/%s/%s.csv", c->o->out_dir, c->name, spec);

    run_opts_t ro = { .trace_path = want ? trace : NULL, .trace_every_ms = 20 };
    scn_result_t r;
    run_scenario(p, &ro, &r, line, sizeof line);
    if (c->summary)
        summary_row(c->summary, p, &r, want ? trace : NULL);
    c->runs++;
    c->passes += r.pass;
    if (c->o->verbose)
        printf("  %s\n", line);
    return r;
}

static void sweep_end(sweep_ctx_t *c)
{
    if (c->summary)
        fclose(c->summary);
    printf("%s: %d runs, %d pass\n", c->name, c->runs, c->passes);
}

/* ====================================================================== */
/* a. Emergency stop                                                      */
/* ====================================================================== */

#define A_NV 11
#define A_NB 7
static const float A_V[A_NV] = { 0.20f, 0.25f, 0.30f, 0.35f, 0.40f, 0.45f,
                                 0.50f, 0.55f, 0.60f, 0.65f, 0.70f };
static const float A_B[A_NB] = { 1.0f, 1.5f, 2.0f, 2.5f, 3.0f, 3.5f, 4.0f };

void sweep_estop(const sweep_opts_t *o)
{
    sweep_ctx_t c;
    sweep_begin(&c, o, "estop");
    const int seeds = o->seeds > 0 ? o->seeds : 10;

    /* belief 0 = firmware knows the true braking decel (measured);
     * belief 2 = firmware assumes the nominal 2 m/s^2 whatever the truth */
    const float beliefs[2] = { 0.0f, 2.0f };
    for (int sw = 0; sw <= 1; sw++) {
        for (int bi = 0; bi < 2; bi++) {
            printf("\nsweep=%d belief=%s: min gap over %d seeds (cm), X = collision\n",
                   sw, bi ? "nominal 2.0" : "true", seeds);
            printf("brake |");
            for (int i = 0; i < A_NV; i++) printf(" %5.2f", (double)A_V[i]);
            printf(" | vmax  lat_fw lat_true\n");

            for (int bj = 0; bj < A_NB; bj++) {
                float vmax = 0.0f, lfw = 0.0f, ltrue = 0.0f;
                bool all_ok = true;
                printf(" %4.1f |", (double)A_B[bj]);
                for (int vi = 0; vi < A_NV; vi++) {
                    float gmin = INFINITY;
                    bool coll = false, ok = true;
                    for (int s = 0; s < seeds; s++) {
                        scn_params_t p;
                        scn_defaults(&p, SCN_ESTOP);
                        p.v = A_V[vi]; p.brake = A_B[bj]; p.belief = beliefs[bi];
                        p.sweep = sw; p.seed = (uint32_t)(s + 1);
                        const scn_result_t r = sweep_run(&c, &p, s == 0);
                        if (r.gap_final < gmin) gmin = r.gap_final;
                        coll |= r.collisions > 0;
                        ok &= r.pass;
                        if (r.lat_fw_ms > lfw) lfw = r.lat_fw_ms;
                        if (r.lat_true_ms > ltrue) ltrue = r.lat_true_ms;
                    }
                    if (coll) printf("     X");
                    else      printf(" %5.1f", (double)(gmin * 100.0f));
                    all_ok &= ok;
                    if (all_ok) vmax = A_V[vi];
                }
                printf(" | %.2f %6.1f %6.1f\n", (double)vmax, (double)lfw, (double)ltrue);
            }
        }
    }
    sweep_end(&c);
}

/* ====================================================================== */
/* b. Blind spots                                                         */
/* ====================================================================== */

typedef struct {
    int   kase;
    float ahead;
    int   n;
    float off[10];
} blind_set_t;

static const blind_set_t B_SETS[] = {
    { BLIND_POST,  2.0f,  7, { -0.07f, -0.05f, -0.03f, 0.0f, 0.03f, 0.05f, 0.07f } },
    { BLIND_LEG,   2.0f,  7, { -0.07f, -0.05f, -0.03f, 0.0f, 0.03f, 0.05f, 0.07f } },
    { BLIND_CHAIR, 2.0f,  5, { -0.30f, -0.15f, 0.0f, 0.15f, 0.30f } },
    { BLIND_WALL,  2.0f,  8, { 0.0f, 15.0f, 30.0f, 40.0f, 45.0f, 50.0f, 60.0f, 70.0f } },
    { BLIND_BOX,   2.0f,  6, { 0.07f, 0.05f, 0.03f, 0.0f, -0.03f, -0.05f } },
    { BLIND_NEAR,  0.15f, 4, { -0.06f, -0.04f, 0.04f, 0.06f } },
    { BLIND_NEAR,  0.25f, 4, { -0.06f, -0.04f, 0.04f, 0.06f } },
    { BLIND_NEAR,  0.35f, 4, { -0.06f, -0.04f, 0.04f, 0.06f } },
};

#define B_NSWEEP 4    /* patterns 0..3, see car_config_sweep() */

void sweep_blind(const sweep_opts_t *o)
{
    sweep_ctx_t c;
    sweep_begin(&c, o, "blind");
    const int seeds = o->seeds > 0 ? o->seeds : 5;
    const float speeds[2] = { 0.3f, 0.5f };

    printf("\nsweep patterns: 0 none, 1 +/-30, 2 +/-15, 3 +/-20\n");
    printf("%-6s %-5s %-4s | %6s %6s %8s %10s %5s\n", "case", "ahead", "v",
           "detect", "coll", "bumper", "impact", "runs");
    for (size_t k = 0; k < sizeof B_SETS / sizeof B_SETS[0]; k++) {
        const blind_set_t *bs = &B_SETS[k];
        for (int vi = 0; vi < 2; vi++) {
            for (int sw = 0; sw < B_NSWEEP; sw++) {
                int n = 0, det = 0, coll = 0, bump = 0;
                float imp = 0.0f;
                for (int i = 0; i < bs->n; i++) {
                    for (int s = 0; s < seeds; s++) {
                        scn_params_t p;
                        scn_defaults(&p, SCN_BLIND);
                        p.kase = bs->kase; p.off = bs->off[i]; p.ahead = bs->ahead;
                        p.sweep = sw; p.v = speeds[vi]; p.seed = (uint32_t)(s + 1);
                        const scn_result_t r = sweep_run(&c, &p, s == 0);
                        n++;
                        det  += r.target_echoes > 0;
                        if (r.collisions) {
                            coll++;
                            bump += r.bumper_on_hit;
                            imp  += r.impact_speed;
                        }
                    }
                }
                printf("%-6s %-5.2f %-4.1f sweep=%d | %5.0f%% %5.0f%% %7.0f%% %6.2f m/s %5d\n",
                       scn_blind_name(bs->kase), (double)bs->ahead, (double)speeds[vi], sw,
                       100.0 * det / n, 100.0 * coll / n,
                       coll ? 100.0 * bump / coll : 0.0,
                       coll ? (double)(imp / (float)coll) : 0.0, n);
            }
        }
    }
    sweep_end(&c);
}

/* ====================================================================== */
/* c. Driving straight                                                    */
/* ====================================================================== */

void sweep_straight(const sweep_opts_t *o)
{
    sweep_ctx_t c;
    sweep_begin(&c, o, "straight");
    const int seeds = o->seeds > 0 ? o->seeds : 6;
    const float mms[5] = { -0.10f, -0.05f, 0.0f, 0.05f, 0.10f };
    const float speeds[2] = { 0.3f, 0.5f };
    static const char *mode[3] = { "no gyro", "gyro, no calib", "gyro + calib" };

    printf("\n%-16s %-5s | %9s %9s %9s\n", "mode", "v", "lat max", "lat mean", "pass");
    for (int g = 0; g <= 2; g++) {
        for (int vi = 0; vi < 2; vi++) {
            float worst = 0.0f, sum = 0.0f;
            int n = 0, pass = 0;
            for (int m = 0; m < 5; m++) {
                for (int s = 0; s < seeds; s++) {
                    scn_params_t p;
                    scn_defaults(&p, SCN_STRAIGHT);
                    p.gyro = g; p.mm = mms[m]; p.v = speeds[vi];
                    p.seed = (uint32_t)(s + 1);
                    p.bias = (s & 1) ? 1.5f : -1.5f;   /* both bias signs */
                    const scn_result_t r = sweep_run(&c, &p, s == 0);
                    if (r.lat_max > worst) worst = r.lat_max;
                    sum += r.lat_max;
                    n++;
                    pass += r.pass;
                }
            }
            printf("%-16s %-5.2f | %7.1fcm %7.1fcm %5d/%d\n", mode[g], (double)speeds[vi],
                   (double)(worst * 100.0f), (double)(sum / (float)n * 100.0f), pass, n);
        }
    }
    sweep_end(&c);
}

/* ====================================================================== */
/* d. Link loss                                                           */
/* ====================================================================== */

void sweep_linkloss(const sweep_opts_t *o)
{
    sweep_ctx_t c;
    sweep_begin(&c, o, "linkloss");
    const int seeds = o->seeds > 0 ? o->seeds : 3;
    const float speeds[6] = { 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f };
    const float brakes[3] = { 1.0f, 2.0f, 4.0f };

    printf("\ndistance travelled after the last command (cm), max over %d seeds\n", seeds);
    printf("brake |");
    for (int i = 0; i < 6; i++) printf(" %5.2f", (double)speeds[i]);
    printf("\n");
    for (int b = 0; b < 3; b++) {
        printf(" %4.1f |", (double)brakes[b]);
        for (int i = 0; i < 6; i++) {
            float worst = 0.0f;
            for (int s = 0; s < seeds; s++) {
                scn_params_t p;
                scn_defaults(&p, SCN_LINKLOSS);
                p.v = speeds[i]; p.brake = brakes[b]; p.seed = (uint32_t)(s + 1);
                const scn_result_t r = sweep_run(&c, &p, s == 0);
                if (r.dist_after_cut > worst) worst = r.dist_after_cut;
            }
            printf(" %5.1f", (double)(worst * 100.0f));
        }
        printf("\n");
    }
    sweep_end(&c);
}
