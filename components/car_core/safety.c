/*
 * Emergency braking, speed governor, bumper and stale-command stop.
 * See safety.h for the rules.
 */
#include "safety.h"

#include <math.h>
#include <string.h>

#define STOPPED_MPS 0.02f   /* below this the car counts as stopped */

void safety_init(safety_t *s)
{
    memset(s, 0, sizeof *s);
    s->free_m = 4.0f;
}

/* Sensor pose at a reading's trigger time, back-projected from the current
 * estimate (straight-line motion over the short queueing delay). */
static void sensor_pose(const car_config_t *c, const estimator_t *e,
                        const range_reading_t *r, int64_t now_us,
                        float *sx, float *sy, float *beam)
{
    float age = (float)(now_us - r->t_us) * 1e-6f;
    if (age < 0.0f)
        age = 0.0f;
    const float back = e->v * age;
    const float yaw  = e->yaw - e->yaw_rate * age;
    const float ox   = e->x - back * cosf(e->yaw);
    const float oy   = e->y - back * sinf(e->yaw);
    *sx   = ox + c->sensor_x_m * cosf(yaw);
    *sy   = oy + c->sensor_x_m * sinf(yaw);
    *beam = yaw + r->pan_rad;
}

static void add_point(safety_t *s, float x, float y, int64_t t_us)
{
    int slot = -1;
    for (int i = 0; i < SAFETY_POINTS && slot < 0; i++)
        if (!s->pt[i].valid)
            slot = i;
    if (slot < 0) {                       /* full: overwrite the oldest */
        slot = 0;
        for (int i = 1; i < SAFETY_POINTS; i++)
            if (s->pt[i].t_us < s->pt[slot].t_us)
                slot = i;
    }
    s->pt[slot] = (obs_point_t){ .valid = true, .t_us = t_us, .x = x, .y = y };
}

void safety_on_range(safety_t *s, const car_config_t *c,
                     const estimator_t *e, const range_reading_t *r,
                     int64_t now_us)
{
    float sx, sy, beam;
    sensor_pose(c, e, r, now_us, &sx, &sy, &beam);

    /* 1. Update the memory with what this beam says:
     *    - points anywhere in the cone at about the measured range are the
     *      same reflector seen again: superseded by the fresh points below;
     *    - points nearer than the range in the beam's *central* part would
     *      certainly have echoed: free space, forget them.
     *    The weak outer cone proves nothing, so a post that slides out of
     *    the beam as we approach stays remembered until it expires. */
    /* no echo only proves free space out to the listen window's range */
    const float reach = r->echo ? r->dist_m : car_config_listen_range(c);
    const float cone  = c->us_cone_half_rad + DEG2RAD(0.5f);
    const float core  = SAFETY_CLEAR_CORE * c->us_cone_half_rad;
    for (int i = 0; i < SAFETY_POINTS; i++) {
        obs_point_t *p = &s->pt[i];
        if (!p->valid)
            continue;
        const float dx = p->x - sx, dy = p->y - sy;
        const float ang = fabsf(wrap_pi(atan2f(dy, dx) - beam));
        const float d   = sqrtf(dx * dx + dy * dy);
        const bool same = r->echo && ang <= cone && fabsf(d - reach) < SAFETY_CLEAR_TOL_M;
        const bool seen_through = ang <= core && d < reach - SAFETY_CLEAR_TOL_M;
        if (same || seen_through)
            p->valid = false;
    }

    /* 2. Remember the echo as an arc: the HC-SR04 reports the nearest
     *    reflector anywhere in its cone, so keep the beam centre and both
     *    edges. Far echoes cannot matter for stopping and are skipped. */
    if (r->echo && r->dist_m <= SAFETY_KEEP_M) {
        for (int k = -1; k <= 1; k++) {
            const float a = beam + (float)k * c->us_cone_half_rad;
            add_point(s, sx + r->dist_m * cosf(a), sy + r->dist_m * sinf(a), r->t_us);
        }
    }
}

/* Free distance from the front bumper to the nearest remembered obstacle
 * point inside the car's corridor (body half-width + lateral margin). */
static float free_distance(safety_t *s, const car_config_t *c,
                           const estimator_t *e, int64_t now_us)
{
    float best = c->us_max_m;
    const float cy = cosf(e->yaw), sy = sinf(e->yaw);
    const float half = c->half_width_m + c->lateral_margin_m;
    const int64_t mem_us = (int64_t)(c->range_memory_s * 1e6f);
    float f_pt[SAFETY_POINTS];               /* per-point free distance */

    for (int i = 0; i < SAFETY_POINTS; i++) {
        obs_point_t *p = &s->pt[i];
        f_pt[i] = INFINITY;
        if (!p->valid)
            continue;
        if (now_us - p->t_us > mem_us) {
            p->valid = false;                     /* forget old points */
            continue;
        }
        const float dx = p->x - e->x, dy = p->y - e->y;
        const float xc =  dx * cy + dy * sy;      /* current car frame */
        const float yc = -dx * sy + dy * cy;
        if (fabsf(yc) > half || xc < c->front_m - 0.03f)
            continue;
        f_pt[i] = xc > c->front_m ? xc - c->front_m : 0.0f;
        if (f_pt[i] < best)
            best = f_pt[i];
    }

    /* Time stamp of the freshest observation of the limiting obstacle
     * (points within 3 cm of the nearest): the age of the data the brake
     * decision rests on. */
    int64_t t = 0;
    for (int i = 0; i < SAFETY_POINTS; i++)
        if (f_pt[i] <= best + 0.03f && s->pt[i].t_us > t)
            t = s->pt[i].t_us;
    s->free_t_us = t ? t : now_us;
    return best;
}

float safety_brake_distance(const car_config_t *c, float v)
{
    /* With the H-bridge braking, speed decays first-order (tau) but no
     * faster than brake_decel: constant deceleration down to v = a*tau,
     * then exponential decay, which covers a further v*tau. */
    if (v <= 0.0f)
        return 0.0f;
    const float a  = c->brake_decel;
    const float vt = a * c->tau_motor_s;
    if (v <= vt)
        return v * c->tau_motor_s;
    return (v * v - vt * vt) / (2.0f * a) + vt * c->tau_motor_s;
}

float safety_stop_distance(const car_config_t *c, float v, float free)
{
    if (v <= 0.0f)
        return c->margin_m;
    const float t = car_config_reaction_time(c, free);
    return v * t + safety_brake_distance(c, v) + c->margin_m;
}

float safety_safe_speed(const car_config_t *c, float free)
{
    if (free <= c->margin_m)
        return 0.0f;
    /* d_stop(v) is monotonic in v: bisect for d_stop(v) = free */
    float lo = 0.0f, hi = 2.0f * c->v_max;
    for (int i = 0; i < 20; i++) {
        const float mid = 0.5f * (lo + hi);
        if (safety_stop_distance(c, mid, free) > free)
            hi = mid;
        else
            lo = mid;
    }
    return lo;
}

float safety_update(safety_t *s, const car_config_t *c, const estimator_t *e,
                    int64_t now_us, uint8_t bumper, float v_request,
                    bool remote_stale)
{
    s->free_m = free_distance(s, c, e, now_us);
    s->stop_m = safety_stop_distance(c, e->v, s->free_m);

    if (bumper)
        s->bumped = true;

    float v = v_request;
    s->reason = SAFE_OK;

    /* reversing is blind (no rear sensor): only a slow crawl */
    if (v < -c->v_reverse_max)
        v = -c->v_reverse_max;

    if (c->ebrake_enabled) {
        if (!s->ebrake && e->v > STOPPED_MPS && s->free_m < s->stop_m) {
            s->ebrake = true;
            s->ebrakes++;
            s->last_latency_us = now_us - s->free_t_us;
            if (s->last_latency_us > s->max_latency_us)
                s->max_latency_us = s->last_latency_us;
        }
        /* release once stopped and the request itself would be safe */
        if (s->ebrake && fabsf(e->v) < STOPPED_MPS &&
            s->free_m > safety_stop_distance(c, v, s->free_m) + 0.05f)
            s->ebrake = false;
    } else {
        s->ebrake = false;
    }

    if (c->governor_enabled && v > 0.0f) {
        const float vg = c->governor_factor * safety_safe_speed(c, s->free_m);
        if (vg < v) {
            v = vg < 0.0f ? 0.0f : vg;
            s->reason = SAFE_GOVERNED;
        }
    }

    if (s->ebrake && v > 0.0f) { v = 0.0f; s->reason = SAFE_EBRAKE; }
    if (remote_stale)          { v = 0.0f; s->reason = SAFE_STALE_CMD; }
    if (s->bumped)             { v = 0.0f; s->reason = SAFE_BUMPER; }

    s->v_allowed = v;
    return v;
}

void safety_clear_latches(safety_t *s)
{
    s->bumped = false;
    if (s->reason == SAFE_BUMPER)
        s->reason = SAFE_OK;
}
