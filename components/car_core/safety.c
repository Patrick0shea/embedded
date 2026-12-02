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

static int pan_bin(float pan_rad)
{
    int b = (int)lroundf(RAD2DEG(pan_rad) / 5.0f) + SAFETY_BINS / 2;
    return b < 0 ? 0 : b >= SAFETY_BINS ? SAFETY_BINS - 1 : b;
}

void safety_on_range(safety_t *s, const car_config_t *c,
                     const estimator_t *e, const range_reading_t *r,
                     int64_t now_us)
{
    range_slot_t *sl = &s->slot[pan_bin(r->pan_rad)];
    /* back-project the pose to the trigger time (straight-line motion) */
    const float age = (float)(now_us - r->t_us) * 1e-6f;
    const float back = e->v * (age > 0.0f ? age : 0.0f);
    *sl = (range_slot_t){
        .valid = true, .echo = r->echo, .t_us = r->t_us,
        .dist = r->dist_m, .pan = r->pan_rad,
        .ox = e->x - back * cosf(e->yaw),
        .oy = e->y - back * sinf(e->yaw),
        .oyaw = e->yaw - e->yaw_rate * age,
    };
    (void)c;
}

/* Free distance from the front bumper to the nearest remembered obstacle
 * point inside the car's corridor. Each reading is expanded to three
 * points (beam centre and both cone edges) because the HC-SR04 reports
 * the nearest reflector anywhere in its cone. */
static float free_distance(safety_t *s, const car_config_t *c,
                           const estimator_t *e, int64_t now_us)
{
    float   best   = c->us_max_m;
    int64_t best_t = now_us;
    const float cy = cosf(e->yaw), sy = sinf(e->yaw);
    const float half = c->half_width_m + c->lateral_margin_m;
    const int64_t mem_us = (int64_t)(c->range_memory_s * 1e6f);

    for (int i = 0; i < SAFETY_BINS; i++) {
        range_slot_t *sl = &s->slot[i];
        if (!sl->valid)
            continue;
        if (now_us - sl->t_us > mem_us) {
            sl->valid = false;                    /* forget old readings */
            continue;
        }
        if (!sl->echo)
            continue;

        const float sx = sl->ox + c->sensor_x_m * cosf(sl->oyaw);
        const float sy0 = sl->oy + c->sensor_x_m * sinf(sl->oyaw);
        for (int k = -1; k <= 1; k++) {
            const float a  = sl->oyaw + sl->pan + (float)k * c->us_cone_half_rad;
            const float dx = sx  + sl->dist * cosf(a) - e->x;
            const float dy = sy0 + sl->dist * sinf(a) - e->y;
            const float xc =  dx * cy + dy * sy;  /* into the current car frame */
            const float yc = -dx * sy + dy * cy;
            if (fabsf(yc) > half || xc < c->front_m - 0.03f)
                continue;
            float f = xc - c->front_m;
            if (f < 0.0f)
                f = 0.0f;
            if (f < best) {
                best   = f;
                best_t = sl->t_us;
            }
        }
    }
    s->free_t_us = best_t;
    return best;
}

float safety_stop_distance(const car_config_t *c, float v, float free)
{
    if (v <= 0.0f)
        return c->margin_m;
    const float t = car_config_reaction_time(c, free);
    return v * t + v * v / (2.0f * c->brake_decel) + c->margin_m;
}

float safety_safe_speed(const car_config_t *c, float free)
{
    const float room = free - c->margin_m;
    if (room <= 0.0f)
        return 0.0f;
    const float a = c->brake_decel;
    const float t = car_config_reaction_time(c, free);
    /* positive root of v^2/(2a) + v t - room = 0 */
    return a * (-t + sqrtf(t * t + 2.0f * room / a));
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
}
