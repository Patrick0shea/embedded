/*
 * Shared test scenarios: world set-up, command stream, ground-truth
 * monitor and pass/fail rules. See sim_scenario.h.
 */
#include "sim_scenario.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim_room.h"
#include "sim_rng.h"

#define STILL_MPS      0.005f
#define STILL_US       300000

static const char *const k_names[SCN_COUNT] = {
    "square", "estop", "blind", "straight", "linkloss",
};
static const char *const k_blind[BLIND_COUNT] = {
    "post", "leg", "chair", "wall", "box", "near",
};

const char *scn_name(scn_id_t id)
{
    return id < SCN_COUNT ? k_names[id] : "?";
}

const char *scn_blind_name(int kase)
{
    return kase >= 0 && kase < BLIND_COUNT ? k_blind[kase] : "?";
}

/* ====================================================================== */
/* Parameters                                                             */
/* ====================================================================== */

void scn_defaults(scn_params_t *p, scn_id_t id)
{
    *p = (scn_params_t){
        .id = id, .v = 0.4f, .brake = 2.0f, .belief = 0.0f, .sweep = 0,
        .gov = -1, .kase = BLIND_POST, .off = 0.06f, .ahead = 2.0f, .gyro = 2,
        .mm = 0.10f, .bias = 1.5f, .rate = 10.0f, .seed = 1,
    };
    switch (id) {
    case SCN_SQUARE:   p->v = 0.3f; break;
    case SCN_ESTOP:    p->v = 0.5f; break;
    case SCN_LINKLOSS: p->v = 0.5f; break;
    default: break;
    }
}

static bool set_key(scn_params_t *p, const char *key, const char *val)
{
    char *end = NULL;
    const float f = strtof(val, &end);
    const bool num = end != val && *end == '\0';

    if (strcmp(key, "case") == 0) {
        for (int i = 0; i < BLIND_COUNT; i++)
            if (strcmp(val, k_blind[i]) == 0) { p->kase = i; return true; }
        if (num) { p->kase = (int)f; return true; }
        return false;
    }
    if (!num)
        return false;
    if      (strcmp(key, "v") == 0)      p->v = f;
    else if (strcmp(key, "brake") == 0)  p->brake = f;
    else if (strcmp(key, "belief") == 0) p->belief = f;
    else if (strcmp(key, "sweep") == 0)  p->sweep = (int)f;
    else if (strcmp(key, "gov") == 0)    p->gov = (int)f;
    else if (strcmp(key, "off") == 0)    p->off = f;
    else if (strcmp(key, "ahead") == 0)  p->ahead = f;
    else if (strcmp(key, "gyro") == 0)   p->gyro = (int)f;
    else if (strcmp(key, "mm") == 0)     p->mm = f;
    else if (strcmp(key, "bias") == 0)   p->bias = f;
    else if (strcmp(key, "rate") == 0)   p->rate = f;
    else if (strcmp(key, "seed") == 0)   p->seed = (uint32_t)f;
    else return false;
    return true;
}

bool scn_parse(const char *spec, scn_params_t *p)
{
    char buf[160];
    strncpy(buf, spec, sizeof buf - 1);
    buf[sizeof buf - 1] = '\0';

    char *tok = buf;
    bool first = true;
    while (*tok) {
        while (*tok == ' ' || *tok == '\t' || *tok == '\n' || *tok == '\r')
            tok++;
        if (!*tok)
            break;
        char *end = tok;
        while (*end && *end != ' ' && *end != '\t' && *end != '\n' && *end != '\r')
            end++;
        const char more = *end;
        *end = '\0';

        if (first) {
            int id = -1;
            for (int i = 0; i < SCN_COUNT; i++)
                if (strcmp(tok, k_names[i]) == 0) id = i;
            if (id < 0)
                return false;
            scn_defaults(p, (scn_id_t)id);
            first = false;
        } else {
            char *eq = strchr(tok, '=');
            if (!eq)
                return false;
            *eq = '\0';
            if (!set_key(p, tok, eq + 1))
                return false;
        }
        if (!more)
            break;
        tok = end + 1;
    }
    return !first;
}

int scn_spec(const scn_params_t *p, char *buf, size_t n)
{
    switch (p->id) {
    case SCN_ESTOP:
        return snprintf(buf, n, "estop v=%.2f brake=%.1f belief=%.1f sweep=%d gov=%d seed=%u",
                        (double)p->v, (double)p->brake, (double)p->belief, p->sweep,
                        p->gov, (unsigned)p->seed);
    case SCN_BLIND:
        return snprintf(buf, n, "blind case=%s off=%.3g ahead=%.2f sweep=%d v=%.2f seed=%u",
                        scn_blind_name(p->kase), (double)p->off, (double)p->ahead,
                        p->sweep, (double)p->v, (unsigned)p->seed);
    case SCN_STRAIGHT:
        return snprintf(buf, n, "straight gyro=%d mm=%.2f bias=%.2f v=%.2f seed=%u",
                        p->gyro, (double)p->mm, (double)p->bias, (double)p->v,
                        (unsigned)p->seed);
    case SCN_LINKLOSS:
        return snprintf(buf, n, "linkloss v=%.2f rate=%.0f brake=%.1f seed=%u",
                        (double)p->v, (double)p->rate, (double)p->brake, (unsigned)p->seed);
    default:
        return snprintf(buf, n, "%s v=%.2f", scn_name(p->id), (double)p->v);
    }
}

void scn_configure(const scn_params_t *p, sim_params_t *phys, car_config_t *cfg)
{
    phys->brake_decel   = p->brake;
    phys->mismatch      = p->mm;
    phys->gyro_bias_dps = p->bias;
    phys->seed          = p->seed;

    cfg->brake_decel = p->belief > 0.0f ? p->belief : p->brake;
    car_config_sweep(cfg, p->sweep);

    /* the e-stop test measures the emergency brake alone */
    const int gov_default = p->id == SCN_ESTOP ? 0 : 1;
    cfg->governor_enabled = (p->gov < 0 ? gov_default : p->gov) != 0;

    cfg->use_gyro       = p->gyro >= 1;
    cfg->gyro_calibrate = p->gyro >= 2;
}

/* ====================================================================== */
/* World set-up                                                           */
/* ====================================================================== */

static void build_blind(scn_t *s, sim_world_t *w, sim_rng_t *r)
{
    const scn_params_t *p = &s->p;
    const float hl = w->p.length_m / 2;
    s->x0 = 1.5f; s->y0 = 3.0f; s->yaw0 = 0.0f;
    const float jit = p->ahead > 0.5f ? 0.05f : 0.01f;
    const float xt = s->x0 + hl + p->ahead + sim_rng_range(r, -jit, jit);
    const float yt = s->y0 + p->off;

    s->target_ob = w->n_ob;
    switch (p->kase) {
    case BLIND_POST:
    case BLIND_NEAR:
        sim_add_circle(w, xt, yt, 0.020f, TAG_PROBE);
        break;
    case BLIND_LEG:
        sim_add_circle(w, xt, yt, 0.010f, TAG_PROBE);
        break;
    case BLIND_CHAIR:
        sim_add_legs(w, xt + 0.21f, yt, 0.42f, 0.42f, sim_rng_range(r, -0.8f, 0.8f), 0.010f);
        break;
    case BLIND_WALL: {
        /* smooth wall through (xt, y0) whose normal is `off` degrees away
         * from the car's line of travel */
        const float th = p->off * (float)(M_PI / 180.0);
        const float dx = sinf(th), dy = cosf(th);
        sim_add_segment(w, xt - 2.5f * dx, s->y0 - 2.5f * dy,
                        xt + 2.5f * dx, s->y0 + 2.5f * dy, TAG_PROBE, true);
        break;
    }
    case BLIND_BOX: {
        /* 0.6 m box, front face square-on, inner edge at y0 + off; it
         * lies to the left for off >= 0, to the right otherwise */
        const float side = p->off >= 0.0f ? 1.0f : -1.0f;
        sim_add_box(w, xt + 0.3f, yt + side * 0.3f, 0.6f, 0.6f, 0.0f, TAG_PROBE);
        break;
    }
    }
    s->target_n = w->n_ob - s->target_ob;
    s->first = (nav_cmd_t){ .type = NAV_CMD_DRIVE_UNTIL_BLOCKED, .speed = p->v };
    s->t_limit_us = (int64_t)((s->calib_s + 15.0f) * 1e6f);
}

void scn_build(scn_t *s, const scn_params_t *p, const car_config_t *cfg,
               sim_world_t *w)
{
    memset(s, 0, sizeof *s);
    s->p = *p;
    s->target_ob = -1;
    s->calib_s = cfg->gyro_calibrate ? cfg->calib_time_s : 0.0f;
    s->gap_min = INFINITY;

    sim_rng_t r;                          /* scenario jitter, not sensor noise */
    sim_rng_seed(&r, 0x5CE7A510ull + p->seed);

    sim_room_build(w, ROOM_EMPTY, 0);
    const float hl = w->p.length_m / 2;

    switch (p->id) {
    case SCN_SQUARE:
        s->x0 = 4.5f; s->y0 = 2.0f;
        s->first = (nav_cmd_t){ .type = NAV_CMD_MISSION_SQUARE, .speed = p->v, .value = 1.0f };
        s->t_limit_us = (int64_t)((s->calib_s + 80.0f) * 1e6f);
        break;

    case SCN_ESTOP:
        /* wall at x = 8 m, 2.5 m ahead; jitter the start so the wall is
         * crossed at a random phase of the 60 ms ranging cycle */
        s->x0 = w->room_w - 2.5f - hl + sim_rng_range(&r, -0.1f, 0.1f);
        s->y0 = 3.0f + sim_rng_range(&r, -0.3f, 0.3f);
        s->first = (nav_cmd_t){ .type = NAV_CMD_DRIVE_UNTIL_BLOCKED, .speed = p->v };
        s->t_limit_us = (int64_t)((s->calib_s + 20.0f) * 1e6f);
        break;

    case SCN_BLIND:
        build_blind(s, w, &r);
        break;

    case SCN_STRAIGHT:
        s->x0 = 1.0f; s->y0 = 3.0f;
        s->first = (nav_cmd_t){ .type = NAV_CMD_DRIVE_STRAIGHT, .speed = p->v, .value = 3.0f };
        s->t_limit_us = (int64_t)((s->calib_s + 30.0f) * 1e6f);
        break;

    case SCN_LINKLOSS:
        s->x0 = 0.6f; s->y0 = 3.0f;
        s->streaming = true;
        {
            /* cut just after a command instant, so "after the cut" means
             * "after the last command that was sent" */
            const int64_t period = (int64_t)(1e6f / p->rate);
            const int64_t k = (int64_t)ceilf((s->calib_s + 3.3f) * 1e6f / (float)period);
            s->t_cut_us = k * period + 1;
        }
        s->t_limit_us = s->t_cut_us + 15000000;
        break;

    default:
        break;
    }
    s->first_sent = s->streaming;          /* streams have no "first" */
    sim_set_pose(w, s->x0, s->y0, s->yaw0);
}

/* ====================================================================== */
/* Command source                                                         */
/* ====================================================================== */

bool scn_next_command(scn_t *s, int64_t t_us, nav_cmd_t *cmd)
{
    if (!s->first_sent) {
        s->first_sent = true;
        *cmd = s->first;
        cmd->seq = ++s->seq;
        cmd->t_sent_us = t_us;
        return true;
    }
    if (s->streaming && t_us < s->t_cut_us && t_us >= s->next_cmd_us) {
        s->next_cmd_us += (int64_t)(1e6f / s->p.rate);
        *cmd = (nav_cmd_t){
            .type = NAV_CMD_DRIVE, .mode = HEADING_ABS, .speed = s->p.v,
            .heading = 0.0f, .seq = ++s->seq, .t_sent_us = t_us,
        };
        return true;
    }
    return false;
}

/* ====================================================================== */
/* Ground-truth monitor                                                   */
/* ====================================================================== */

static float lateral(const scn_t *s, const sim_world_t *w)
{
    return -(w->x - s->x0) * sinf(s->yaw0) + (w->y - s->y0) * cosf(s->yaw0);
}

void scn_observe(scn_t *s, const sim_world_t *w)
{
    const float v = 0.5f * (w->vl + w->vr);
    if (fabsf(v) > 0.02f)
        s->moved = true;
    if (fabsf(v) > s->v_peak)
        s->v_peak = fabsf(v);

    if (w->collisions > s->coll_seen) {
        if (s->coll_seen == 0) {          /* first contact */
            s->impact_speed = fabsf(s->v_prev);
            s->bumper_hit   = w->bumper_on_hit;
            s->t_contact_us = w->t_us;
            s->bump_stop_ms = -1.0f;
        }
        s->coll_seen = w->collisions;
    }
    if (s->t_contact_us && s->bump_stop_ms < 0.0f &&
        w->duty_l == 0.0f && w->duty_r == 0.0f)
        s->bump_stop_ms = (float)(w->t_us - s->t_contact_us) * 1e-3f;
    s->v_prev = v;

    const float gap = sim_front_gap(w);
    if (gap < s->gap_min)
        s->gap_min = gap;
    const float lat = fabsf(lateral(s, w));
    if (lat > s->lat_max)
        s->lat_max = lat;

    if (fabsf(v) < STILL_MPS) {
        if (!s->still_since_us)
            s->still_since_us = w->t_us;
    } else {
        s->still_since_us = 0;
    }

    if (s->p.id == SCN_LINKLOSS && !s->cut_done && w->t_us >= s->t_cut_us) {
        s->cut_done    = true;
        s->trav_at_cut = w->travelled;
    }
}

void scn_observe_us(scn_t *s, const sim_us_info_t *info)
{
    if (info->echo && s->target_ob >= 0 && info->echo_ob >= s->target_ob &&
        info->echo_ob < s->target_ob + s->target_n)
        s->target_echoes++;
}

void scn_observe_status(scn_t *s, const sim_world_t *w, const car_status_t *st)
{
    if (st->reason == SAFE_CALIBRATING)
        return;
    if (!s->t_cross_us && s->moved && sim_front_gap(w) < st->stop_m)
        s->t_cross_us = w->t_us;
    if (st->ebrakes > 0 && s->lat_true_ms == 0.0f)
        s->lat_true_ms = s->t_cross_us ? (float)(w->t_us - s->t_cross_us) * 1e-3f
                                       : 0.001f;      /* braked before truth */
}

static bool still_for(const scn_t *s, const sim_world_t *w)
{
    return s->moved && s->still_since_us &&
           w->t_us - s->still_since_us >= STILL_US;
}

bool scn_finished(scn_t *s, const sim_world_t *w, const car_status_t *st)
{
    if (s->done)
        return true;
    if (w->t_us > s->t_limit_us) {
        s->timed_out = true;
        s->done = true;
        return true;
    }
    switch (s->p.id) {
    case SCN_SQUARE:
    case SCN_STRAIGHT:
        s->done = st->mission_done;
        break;
    case SCN_ESTOP:
        /* the firmware may declare the mission over (e.g. bumper abort)
         * while the car is still rolling: wait until it is really still */
        s->done = still_for(s, w);
        break;
    case SCN_BLIND: {
        /* done once still, or once the car is safely past the target */
        const float past = w->x - w->p.length_m / 2 - (s->x0 + s->p.ahead + 1.2f);
        s->done = still_for(s, w) || past > 0.0f;
        break;
    }
    case SCN_LINKLOSS:
        s->done = s->cut_done && still_for(s, w);
        break;
    default:
        break;
    }
    return s->done;
}

/* Expected travel after the last command: timeout at speed, then braking
 * with the true motor model, plus a control period of slack. */
static float linkloss_budget(const sim_world_t *w, float v)
{
    const float a = w->p.brake_decel, tau = w->p.tau_s, vt = a * tau;
    const float brake = v <= vt ? v * tau : (v * v - vt * vt) / (2 * a) + vt * tau;
    return v * (0.5f + 0.01f) + brake;
}

void scn_result(const scn_t *s, const sim_world_t *w, const car_status_t *st,
                scn_result_t *r)
{
    memset(r, 0, sizeof *r);
    r->timed_out     = s->timed_out;
    r->t_end_s       = (float)w->t_us * 1e-6f;
    r->gap_final     = sim_front_gap(w);
    r->gap_min       = s->gap_min;
    r->collisions    = w->collisions;
    r->impact_speed  = s->impact_speed;
    r->bumper_on_hit = s->bumper_hit;
    r->bump_stop_ms  = s->t_contact_us ? s->bump_stop_ms : 0.0f;
    r->v_peak        = s->v_peak;
    r->lat_max       = s->lat_max;
    r->lat_final     = lateral(s, w);
    float he = w->yaw - s->yaw0;
    while (he > (float)M_PI)   he -= 2.0f * (float)M_PI;
    while (he < -(float)M_PI)  he += 2.0f * (float)M_PI;
    r->head_err_deg  = he * (float)(180.0 / M_PI);
    r->along         = (w->x - s->x0) * cosf(s->yaw0) + (w->y - s->y0) * sinf(s->yaw0);
    r->dist_after_cut = s->cut_done ? w->travelled - s->trav_at_cut : 0.0f;
    r->stop_after_cut_s = s->cut_done && s->still_since_us > s->t_cut_us
                        ? (float)(s->still_since_us - s->t_cut_us) * 1e-6f : 0.0f;
    r->target_echoes = s->target_echoes;
    r->ebrakes       = st->ebrakes;
    r->lat_fw_ms     = (float)st->max_brake_latency_us * 1e-3f;
    r->lat_true_ms   = s->lat_true_ms;

    const bool ok = !s->timed_out && r->collisions == 0;
    switch (s->p.id) {
    case SCN_SQUARE:
    case SCN_ESTOP:
        r->pass = ok && r->gap_final >= 0.05f;
        break;
    case SCN_BLIND:
        r->pass = ok;
        break;
    case SCN_STRAIGHT:
        r->pass = ok && r->lat_max <= 0.10f;
        break;
    case SCN_LINKLOSS:
        r->pass = ok && r->dist_after_cut <= linkloss_budget(w, s->p.v) + 0.05f;
        break;
    default:
        r->pass = ok;
        break;
    }
}

int scn_format(const scn_t *s, const scn_result_t *r, char *buf, size_t n)
{
    char spec[128];
    scn_spec(&s->p, spec, sizeof spec);
    const char *v = r->timed_out ? "FAIL(timeout)" : r->pass ? "PASS" : "FAIL";
    switch (s->p.id) {
    case SCN_ESTOP:
        return snprintf(buf, n, "%s | %s gap=%.3f coll=%u impact=%.2f vpeak=%.2f "
                        "ebrakes=%u lat_fw=%.1fms lat_true=%.1fms",
                        spec, v, (double)r->gap_final, (unsigned)r->collisions,
                        (double)r->impact_speed, (double)r->v_peak,
                        (unsigned)r->ebrakes, (double)r->lat_fw_ms, (double)r->lat_true_ms);
    case SCN_BLIND:
        return snprintf(buf, n, "%s | %s coll=%u echoes=%d impact=%.2f bumper=%d "
                        "bump_stop=%.0fms gap=%.3f",
                        spec, v, (unsigned)r->collisions, r->target_echoes,
                        (double)r->impact_speed, r->bumper_on_hit,
                        (double)r->bump_stop_ms, (double)r->gap_final);
    case SCN_STRAIGHT:
        return snprintf(buf, n, "%s | %s lat_max=%.3f lat_end=%.3f head=%.1fdeg along=%.2f",
                        spec, v, (double)r->lat_max, (double)r->lat_final,
                        (double)r->head_err_deg, (double)r->along);
    case SCN_LINKLOSS:
        return snprintf(buf, n, "%s | %s after_cut=%.3fm stop_t=%.2fs coll=%u",
                        spec, v, (double)r->dist_after_cut,
                        (double)r->stop_after_cut_s, (unsigned)r->collisions);
    default:
        return snprintf(buf, n, "%s | %s gap=%.3f coll=%u ebrakes=%u lat_fw=%.1fms",
                        spec, v, (double)r->gap_final, (unsigned)r->collisions,
                        (unsigned)r->ebrakes, (double)r->lat_fw_ms);
    }
}
