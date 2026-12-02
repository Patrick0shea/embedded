/*
 * Test scenarios, shared by the QEMU firmware (hal_sim.c / main.c) and the
 * native harness (sim/harness), so both run the identical world, mission,
 * command stream and pass/fail rule.
 *
 * A scenario is described by a one-line spec, `name key=value ...`, e.g.
 *
 *   square
 *   estop     v=0.5 brake=2 belief=0 sweep=0 seed=3
 *   blind     case=wall off=50 sweep=1 v=0.4
 *   straight  gyro=2 mm=0.1 bias=1.5 v=0.4
 *   linkloss  v=0.7 rate=10
 *
 * Keys (all optional; see scn_defaults):
 *   v       speed (m/s)                 brake  true braking decel (m/s^2)
 *   belief  decel the firmware assumes (0 = same as brake)
 *   sweep   pan pattern: 0 off, 1 +/-30, 2 +/-15, 3 +/-20 (car_config_sweep)
 *   gov     -1 default / 0 off / 1 on
 *   case    blind-spot target: post | leg | chair | wall | box | near
 *   off     lateral offset (m), or wall incidence (deg) for case=wall
 *   ahead   blind: target distance ahead of the front bumper (m)
 *   gyro    0 none / 1 uncalibrated / 2 calibrated
 *   mm      motor mismatch (signed)     bias   gyro bias (deg/s, signed)
 *   rate    command rate (Hz)           seed   noise / jitter seed
 *
 * Lifecycle (both builds):
 *   scn_parse -> scn_configure (physics + firmware parameters)
 *   -> sim_init -> scn_build (world, start pose, monitor reset)
 *   loop: scn_next_command (feed the command queue), scn_observe every
 *         physics step, scn_observe_us after every ultrasonic shot,
 *         scn_observe_status every control step, until scn_finished
 *   -> scn_result -> scn_format
 */
#pragma once

#include <stddef.h>

#include "car_config.h"
#include "car_types.h"
#include "sim_world.h"

typedef enum {
    SCN_SQUARE = 0,   /* phase-1 demo                                    */
    SCN_ESTOP,        /* a: drive at a wall, emergency brake only        */
    SCN_BLIND,        /* b: blind spots (corners, angled walls, legs)    */
    SCN_STRAIGHT,     /* c: 3 m straight run, gyro modes vs mismatch     */
    SCN_LINKLOSS,     /* d: remote commands stop mid-run                 */
    SCN_COUNT,
} scn_id_t;

typedef enum {
    BLIND_POST = 0,   /* 40 mm post (desk leg class)                     */
    BLIND_LEG,        /* 20 mm chair leg ("thin")                        */
    BLIND_CHAIR,      /* a whole chair: four thin legs                   */
    BLIND_WALL,       /* smooth wall crossing the path at an angle       */
    BLIND_BOX,        /* box whose inner edge intrudes into the corridor */
    BLIND_NEAR,       /* 40 mm post already close at a front corner, as
                         after a turn (use with a small `ahead`)         */
    BLIND_COUNT,
} scn_blind_t;

typedef struct {
    scn_id_t id;
    float    v;
    float    brake;
    float    belief;
    int      sweep;
    int      gov;
    int      kase;
    float    off;
    float    ahead;
    int      gyro;
    float    mm;
    float    bias;
    float    rate;
    uint32_t seed;
} scn_params_t;

/* Outcome of one run (ground truth + firmware counters). */
typedef struct {
    bool     pass;
    bool     timed_out;
    float    t_end_s;
    float    gap_final;      /* front gap when finished (m)                 */
    float    gap_min;
    uint32_t collisions;
    float    impact_speed;   /* true speed just before the first contact    */
    bool     bumper_on_hit;  /* bumper switch was pressed at that contact   */
    float    bump_stop_ms;   /* first contact -> motors commanded to brake  */
    float    v_peak;         /* highest true speed                          */
    float    lat_max;        /* straight: max |lateral deviation| (m)       */
    float    lat_final;
    float    head_err_deg;   /* straight: final heading error               */
    float    along;          /* straight: distance along the start heading  */
    float    dist_after_cut; /* linkloss: travel after the last command     */
    float    stop_after_cut_s;
    int      target_echoes;  /* blind: echoes that came from the target     */
    uint32_t ebrakes;
    float    lat_fw_ms;      /* reading trigger -> brake command (firmware) */
    float    lat_true_ms;    /* truth gap < firmware d_stop -> brake command */
} scn_result_t;

/* Run state: the scenario instance plus its ground-truth monitor. */
typedef struct {
    scn_params_t p;
    int      target_ob;      /* first obstacle index of the target, -1     */
    int      target_n;       /* number of obstacles forming the target     */
    float    x0, y0, yaw0;
    float    calib_s;        /* firmware calibration time (start delay)    */
    int64_t  t_limit_us;
    /* command stream */
    bool     first_sent;
    nav_cmd_t first;
    bool     streaming;
    int64_t  next_cmd_us;
    int64_t  t_cut_us;       /* linkloss: stop sending at this time        */
    uint32_t seq;
    /* monitor */
    bool     moved;
    int64_t  still_since_us;
    float    v_prev, v_peak;
    uint32_t coll_seen;
    float    impact_speed;
    bool     bumper_hit;
    int64_t  t_contact_us;
    float    bump_stop_ms;
    float    gap_min, lat_max;
    int      target_echoes;
    float    trav_at_cut;
    bool     cut_done;
    int64_t  t_stop_after_cut_us;
    int64_t  t_cross_us;     /* truth gap first below firmware d_stop      */
    float    lat_true_ms;
    bool     done;
    bool     timed_out;
} scn_t;

const char *scn_name(scn_id_t id);
const char *scn_blind_name(int kase);

/* Defaults for a scenario (sensible single run). */
void scn_defaults(scn_params_t *p, scn_id_t id);

/* Parse a spec line ("estop v=0.5 brake=3"). Returns false if the name is
 * unknown or a key is malformed. */
bool scn_parse(const char *spec, scn_params_t *p);

/* Render params back into a spec line. */
int  scn_spec(const scn_params_t *p, char *buf, size_t n);

/* Adjust physics and firmware parameters for this scenario. */
void scn_configure(const scn_params_t *p, sim_params_t *phys, car_config_t *cfg);

/* Build the world (after sim_init) and reset the monitor. */
void scn_build(scn_t *s, const scn_params_t *p, const car_config_t *cfg,
               sim_world_t *w);

/* Poll the scenario's command source at time t (world clock). Returns true
 * and fills *cmd when a command should be sent now. */
bool scn_next_command(scn_t *s, int64_t t_us, nav_cmd_t *cmd);

/* Monitor hooks. */
void scn_observe(scn_t *s, const sim_world_t *w);                 /* each step */
void scn_observe_us(scn_t *s, const sim_us_info_t *info);         /* each shot */
void scn_observe_status(scn_t *s, const sim_world_t *w,
                        const car_status_t *st);                  /* each control step */

/* Has the run ended (verdict available)? */
bool scn_finished(scn_t *s, const sim_world_t *w, const car_status_t *st);

void scn_result(const scn_t *s, const sim_world_t *w, const car_status_t *st,
                scn_result_t *r);

/* One-line, human readable verdict. */
int  scn_format(const scn_t *s, const scn_result_t *r, char *buf, size_t n);
