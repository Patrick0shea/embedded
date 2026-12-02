/*
 * World geometry, skid-steer car dynamics and sensor models.
 * See sim_world.h for the interface and conventions.
 */
#include "sim_world.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define D2R(d) ((d) * (float)(M_PI / 180.0))
#define R2D(r) ((r) * (float)(180.0 / M_PI))

#define SPEED_OF_SOUND   343.0f
#define NO_ECHO_US       38000u     /* HC-SR04 pulse when nothing returns */

/* ====================================================================== */
/* Parameters                                                             */
/* ====================================================================== */

void sim_params_default(sim_params_t *p)
{
    *p = (sim_params_t){
        .length_m         = 0.263f,
        .width_m          = 0.145f,
        .mass_kg          = 1.1f,
        .wheel_d_m        = 0.065f,
        .track_eff_m      = 0.19f,    /* ~1.5x the 0.125 m geometric track */

        .v_max            = 0.70f,
        .tau_s            = 0.15f,
        .brake_decel      = 2.0f,
        .mismatch         = 0.10f,
        .deadband         = 0.0f,

        .us_x_m           = 0.263f / 2.0f,
        .us_cone_deg      = 15.0f,
        .us_rays          = 7,
        .us_min_m         = 0.02f,
        .us_max_m         = 4.0f,
        .us_noise_m       = 0.01f,
        .us_min_period_s  = 0.060f,
        .us_latency_s     = 0.0005f,
        .us_thin_miss     = true,
        .us_thin_diam_m   = 0.03f,
        .us_thin_range_m  = 1.0f,
        .us_specular_miss = true,
        .us_specular_deg  = 40.0f,
        .servo_rate_dps   = 600.0f,
        .servo_limit_deg  = 90.0f,

        .gyro_noise_dps     = 0.10f,
        .gyro_bias_dps      = 1.5f,
        .gyro_drift_dps_rts = 0.005f,

        .bumper_depth_m   = 0.005f,

        .person_speed     = 0.5f,
        .seed             = 1,
    };
}

/* ====================================================================== */
/* Set-up                                                                 */
/* ====================================================================== */

void sim_init(sim_world_t *w, const sim_params_t *p)
{
    memset(w, 0, sizeof *w);
    w->p = *p;
    sim_rng_seed(&w->rng, p->seed);
    w->last_hit_ob = -1;
}

void sim_clear_obstacles(sim_world_t *w)
{
    w->n_ob = 0;
}

int sim_add_segment(sim_world_t *w, float ax, float ay, float bx, float by,
                    sim_tag_t tag, bool smooth)
{
    if (w->n_ob >= SIM_MAX_OBS)
        return -1;
    w->ob[w->n_ob] = (sim_obstacle_t){
        .kind = OB_SEGMENT, .tag = tag, .smooth = smooth,
        .ax = ax, .ay = ay, .bx = bx, .by = by,
    };
    return w->n_ob++;
}

int sim_add_circle(sim_world_t *w, float cx, float cy, float r, sim_tag_t tag)
{
    if (w->n_ob >= SIM_MAX_OBS)
        return -1;
    w->ob[w->n_ob] = (sim_obstacle_t){
        .kind = OB_CIRCLE, .tag = tag, .cx = cx, .cy = cy, .r = r,
    };
    return w->n_ob++;
}

void sim_add_box(sim_world_t *w, float cx, float cy, float len, float wid,
                 float yaw, sim_tag_t tag)
{
    const float c = cosf(yaw), s = sinf(yaw);
    const float hx[4] = {  len / 2, -len / 2, -len / 2,  len / 2 };
    const float hy[4] = {  wid / 2,  wid / 2, -wid / 2, -wid / 2 };
    float px[4], py[4];
    for (int i = 0; i < 4; i++) {
        px[i] = cx + hx[i] * c - hy[i] * s;
        py[i] = cy + hx[i] * s + hy[i] * c;
    }
    for (int i = 0; i < 4; i++)
        sim_add_segment(w, px[i], py[i], px[(i + 1) % 4], py[(i + 1) % 4], tag, true);
}

void sim_add_legs(sim_world_t *w, float cx, float cy, float len, float wid,
                  float yaw, float leg_r)
{
    const float c = cosf(yaw), s = sinf(yaw);
    for (int i = 0; i < 4; i++) {
        const float hx = (i & 1 ? 1.0f : -1.0f) * (len / 2 - leg_r);
        const float hy = (i & 2 ? 1.0f : -1.0f) * (wid / 2 - leg_r);
        sim_add_circle(w, cx + hx * c - hy * s, cy + hx * s + hy * c, leg_r, TAG_LEG);
    }
}

int sim_add_person(sim_world_t *w, float ax, float ay, float bx, float by,
                   float speed)
{
    const int i = sim_add_circle(w, ax, ay, 0.15f, TAG_PERSON);
    if (i >= 0) {
        sim_obstacle_t *o = &w->ob[i];
        o->moving = speed > 0.0f;
        o->m0x = ax; o->m0y = ay; o->m1x = bx; o->m1y = by;
        o->speed = speed;
        o->s = 0.0f;
        o->dir = 1;
    }
    return i;
}

void sim_set_pose(sim_world_t *w, float x, float y, float yaw)
{
    w->x = x; w->y = y; w->yaw = yaw;
    w->vl = w->vr = w->omega = 0.0f;
    w->in_contact = false;
}

/* ====================================================================== */
/* Geometry helpers                                                       */
/* ====================================================================== */

/* World point -> frame of a pose (x forward, y left). */
static void to_local(float px, float py, float x, float y, float yaw,
                     float *lx, float *ly)
{
    const float c = cosf(yaw), s = sinf(yaw);
    const float dx = px - x, dy = py - y;
    *lx =  dx * c + dy * s;
    *ly = -dx * s + dy * c;
}

/* Does segment (x0,y0)-(x1,y1) touch the box [xmin,xmax]x[ymin,ymax]?
 * Liang-Barsky clipping. */
static bool seg_hits_box(float x0, float y0, float x1, float y1,
                         float xmin, float xmax, float ymin, float ymax)
{
    float t0 = 0.0f, t1 = 1.0f;
    const float dx = x1 - x0, dy = y1 - y0;
    const float p[4] = { -dx, dx, -dy, dy };
    const float q[4] = { x0 - xmin, xmax - x0, y0 - ymin, ymax - y0 };
    for (int i = 0; i < 4; i++) {
        if (p[i] == 0.0f) {
            if (q[i] < 0.0f)
                return false;
        } else {
            const float t = q[i] / p[i];
            if (p[i] < 0.0f) { if (t > t1) return false; if (t > t0) t0 = t; }
            else             { if (t < t0) return false; if (t < t1) t1 = t; }
        }
    }
    return true;
}

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

/* Distance from a point to the box (0 inside). */
static float point_box_dist(float px, float py,
                            float xmin, float xmax, float ymin, float ymax)
{
    const float dx = px - clampf(px, xmin, xmax);
    const float dy = py - clampf(py, ymin, ymax);
    return sqrtf(dx * dx + dy * dy);
}

/* Distance from a point to a segment. */
static float point_seg_dist(float px, float py, float ax, float ay,
                            float bx, float by)
{
    const float vx = bx - ax, vy = by - ay;
    const float l2 = vx * vx + vy * vy;
    float t = l2 > 0.0f ? ((px - ax) * vx + (py - ay) * vy) / l2 : 0.0f;
    t = clampf(t, 0.0f, 1.0f);
    const float dx = px - (ax + t * vx), dy = py - (ay + t * vy);
    return sqrtf(dx * dx + dy * dy);
}

/* Distance between obstacle `o` and a box given in the frame of pose
 * (x, y, yaw). 0 when touching/overlapping. */
static float ob_box_dist(const sim_obstacle_t *o, float x, float y, float yaw,
                         float xmin, float xmax, float ymin, float ymax)
{
    if (o->kind == OB_CIRCLE) {
        float lx, ly;
        to_local(o->cx, o->cy, x, y, yaw, &lx, &ly);
        const float d = point_box_dist(lx, ly, xmin, xmax, ymin, ymax) - o->r;
        return d > 0.0f ? d : 0.0f;
    }
    float ax, ay, bx, by;
    to_local(o->ax, o->ay, x, y, yaw, &ax, &ay);
    to_local(o->bx, o->by, x, y, yaw, &bx, &by);
    if (seg_hits_box(ax, ay, bx, by, xmin, xmax, ymin, ymax))
        return 0.0f;
    float d = point_box_dist(ax, ay, xmin, xmax, ymin, ymax);
    float e = point_box_dist(bx, by, xmin, xmax, ymin, ymax);
    if (e < d) d = e;
    const float cx[4] = { xmin, xmax, xmax, xmin };
    const float cy[4] = { ymin, ymin, ymax, ymax };
    for (int i = 0; i < 4; i++) {
        e = point_seg_dist(cx[i], cy[i], ax, ay, bx, by);
        if (e < d) d = e;
    }
    return d;
}

/* Cheap reject: is obstacle o certainly further than `reach` from (x,y)? */
static bool far_from(const sim_obstacle_t *o, float x, float y, float reach)
{
    if (o->kind == OB_CIRCLE) {
        const float dx = o->cx - x, dy = o->cy - y, R = reach + o->r;
        return dx * dx + dy * dy > R * R;
    }
    return point_seg_dist(x, y, o->ax, o->ay, o->bx, o->by) > reach;
}

/* First obstacle overlapping the car box at a pose (inflated by `grow`),
 * or -1. Obstacle `skip` is ignored. */
static int pose_hit(const sim_world_t *w, float x, float y, float yaw,
                    float grow, int skip)
{
    const float hl = w->p.length_m / 2 + grow, hw = w->p.width_m / 2 + grow;
    const float reach = sqrtf(hl * hl + hw * hw);
    for (int i = 0; i < w->n_ob; i++) {
        if (i == skip || far_from(&w->ob[i], x, y, reach))
            continue;
        if (ob_box_dist(&w->ob[i], x, y, yaw, -hl, hl, -hw, hw) <= 0.0f)
            return i;
    }
    return -1;
}

bool sim_pose_free(const sim_world_t *w, float x, float y, float yaw,
                   float clearance)
{
    return pose_hit(w, x, y, yaw, clearance, -1) < 0;
}

/* ====================================================================== */
/* Actuators                                                              */
/* ====================================================================== */

void sim_set_motors(sim_world_t *w, float left, float right)
{
    w->duty_l = clampf(left, -1.0f, 1.0f);
    w->duty_r = clampf(right, -1.0f, 1.0f);
}

void sim_set_pan(sim_world_t *w, float deg)
{
    w->pan_cmd_deg = clampf(deg, -w->p.servo_limit_deg, w->p.servo_limit_deg);
}

/* ====================================================================== */
/* Dynamics                                                               */
/* ====================================================================== */

/* One side of the drive: first-order response toward duty * v_max * gain,
 * with deceleration limited to brake_decel. */
static float side_step(const sim_params_t *p, float v, float duty, float gain,
                       float dt)
{
    float target = 0.0f;
    if (fabsf(duty) > p->deadband)
        target = duty * p->v_max * gain;
    float dv = (target - v) / p->tau_s * dt;
    const bool slowing = fabsf(target) < fabsf(v) || target * v < 0.0f;
    if (slowing) {
        const float lim = p->brake_decel * dt;
        dv = clampf(dv, -lim, lim);
    }
    return v + dv;
}

static void move_people(sim_world_t *w, float dt)
{
    for (int i = 0; i < w->n_ob; i++) {
        sim_obstacle_t *o = &w->ob[i];
        if (!o->moving)
            continue;
        const float len = hypotf(o->m1x - o->m0x, o->m1y - o->m0y);
        if (len <= 0.0f)
            continue;
        float s = o->s + (float)o->dir * o->speed * dt / len;
        if (s > 1.0f) { s = 1.0f; o->dir = -1; }
        if (s < 0.0f) { s = 0.0f; o->dir = +1; }
        const float ox = o->cx, oy = o->cy;
        o->cx = o->m0x + s * (o->m1x - o->m0x);
        o->cy = o->m0y + s * (o->m1y - o->m0y);
        /* people do not walk into the car: wait instead */
        float lx, ly;
        to_local(o->cx, o->cy, w->x, w->y, w->yaw, &lx, &ly);
        if (point_box_dist(lx, ly, -w->p.length_m / 2 - 0.05f, w->p.length_m / 2 + 0.05f,
                           -w->p.width_m / 2 - 0.05f, w->p.width_m / 2 + 0.05f) < o->r) {
            o->cx = ox; o->cy = oy;
        } else {
            o->s = s;
        }
    }
}

static void update_bumper(sim_world_t *w)
{
    const float hl = w->p.length_m / 2, hw = w->p.width_m / 2;
    const float d = w->p.bumper_depth_m;
    w->bumper = 0;
    for (int i = 0; i < w->n_ob; i++) {
        const sim_obstacle_t *o = &w->ob[i];
        if (far_from(o, w->x, w->y, hl + d + hw))
            continue;
        /* switch plates: thin strips across the front, left and right half */
        if (ob_box_dist(o, w->x, w->y, w->yaw, hl - 0.002f, hl + d, 0.0f, hw) <= 0.0f)
            w->bumper |= BUMPER_LEFT;
        if (ob_box_dist(o, w->x, w->y, w->yaw, hl - 0.002f, hl + d, -hw, 0.0f) <= 0.0f)
            w->bumper |= BUMPER_RIGHT;
    }
}

void sim_step(sim_world_t *w, float dt)
{
    const sim_params_t *p = &w->p;

    move_people(w, dt);

    /* drive train: right side is (1 - m/2), left (1 + m/2) */
    w->vl = side_step(p, w->vl, w->duty_l, 1.0f + p->mismatch / 2, dt);
    w->vr = side_step(p, w->vr, w->duty_r, 1.0f - p->mismatch / 2, dt);

    const float v  = 0.5f * (w->vl + w->vr);
    const float om = (w->vr - w->vl) / p->track_eff_m;
    const float ym = w->yaw + 0.5f * om * dt;           /* mid-point rule */
    const float nx = w->x + v * cosf(ym) * dt;
    const float ny = w->y + v * sinf(ym) * dt;
    const float nyaw = w->yaw + om * dt;

    const int hit = pose_hit(w, nx, ny, nyaw, 0.0f, -1);
    if (hit >= 0 && pose_hit(w, w->x, w->y, w->yaw, 0.0f, -1) < 0) {
        /* would penetrate: stop dead against the obstacle */
        if (!w->in_contact && (fabsf(v) > 0.005f || fabsf(om) > 0.05f)) {
            w->collisions++;
            w->last_hit_ob = hit;
            update_bumper(w);
            w->bumper_on_hit = w->bumper != 0;
        }
        w->in_contact = true;
        w->vl = w->vr = 0.0f;
        w->omega = 0.0f;
    } else {
        w->in_contact = hit >= 0;
        w->travelled += fabsf(v) * dt;
        w->x = nx; w->y = ny; w->yaw = nyaw;
        w->omega = om;
    }

    update_bumper(w);

    /* pan servo slews at a fixed rate */
    const float step = p->servo_rate_dps * dt;
    w->pan_deg += clampf(w->pan_cmd_deg - w->pan_deg, -step, step);

    /* gyro bias random walk */
    w->gyro_drift += p->gyro_drift_dps_rts * sqrtf(dt) * sim_rng_gauss(&w->rng);

    w->t_us += (int64_t)(dt * 1e6f + 0.5f);
}

/* ====================================================================== */
/* Sensors                                                                */
/* ====================================================================== */

float sim_gyro_dps(sim_world_t *w)
{
    const sim_params_t *p = &w->p;
    return R2D(w->omega) + p->gyro_bias_dps + w->gyro_drift +
           p->gyro_noise_dps * sim_rng_gauss(&w->rng);
}

uint8_t sim_bumper(const sim_world_t *w)
{
    return w->bumper;
}

sim_hit_t sim_raycast(const sim_world_t *w, float ox, float oy, float ang,
                      float max_d)
{
    sim_hit_t h = { .dist = INFINITY, .ob = -1, .incidence_deg = 0.0f };
    const float dx = cosf(ang), dy = sinf(ang);
    for (int i = 0; i < w->n_ob; i++) {
        const sim_obstacle_t *o = &w->ob[i];
        float t = INFINITY, nx = 0.0f, ny = 0.0f;
        if (o->kind == OB_SEGMENT) {
            const float ex = o->bx - o->ax, ey = o->by - o->ay;
            const float den = dx * ey - dy * ex;
            if (fabsf(den) < 1e-9f)
                continue;
            const float qx = o->ax - ox, qy = o->ay - oy;
            const float tt = (qx * ey - qy * ex) / den;   /* along the ray */
            const float u  = (qx * dy - qy * dx) / den;   /* along segment */
            if (tt < 0.0f || u < 0.0f || u > 1.0f)
                continue;
            t = tt;
            const float l = hypotf(ex, ey);
            nx = -ey / l; ny = ex / l;
        } else {
            const float fx = ox - o->cx, fy = oy - o->cy;
            const float b = fx * dx + fy * dy;
            const float c = fx * fx + fy * fy - o->r * o->r;
            const float disc = b * b - c;
            if (disc < 0.0f)
                continue;
            const float sq = sqrtf(disc);
            t = -b - sq;
            if (t < 0.0f)
                t = -b + sq;          /* origin inside the circle */
            if (t < 0.0f)
                continue;
            nx = (ox + t * dx - o->cx) / o->r;
            ny = (oy + t * dy - o->cy) / o->r;
        }
        if (t < h.dist && t <= max_d) {
            h.dist = t;
            h.ob   = i;
            h.incidence_deg = R2D(acosf(clampf(fabsf(dx * nx + dy * ny), 0.0f, 1.0f)));
        }
    }
    return h;
}

uint32_t sim_ultrasonic(sim_world_t *w, sim_us_info_t *info)
{
    const sim_params_t *p = &w->p;
    sim_us_info_t inf = { .true_m = INFINITY, .meas_m = INFINITY, .echo_ob = -1 };

    /* the module ignores a trigger while it is still busy */
    if (w->us_triggered &&
        w->t_us - w->us_last_trig_us < (int64_t)(p->us_min_period_s * 0.95f * 1e6f)) {
        inf.ignored = true;
        if (info) *info = inf;
        return 0;
    }
    w->us_triggered    = true;
    w->us_last_trig_us = w->t_us;

    const float sx = w->x + p->us_x_m * cosf(w->yaw);
    const float sy = w->y + p->us_x_m * sinf(w->yaw);
    const float axis = w->yaw + D2R(w->pan_deg);
    const float half = D2R(p->us_cone_deg / 2);
    const int   n    = p->us_rays > 1 ? p->us_rays : 1;

    float best = INFINITY;
    for (int k = 0; k < n; k++) {
        const float a = n > 1 ? axis - half + 2.0f * half * (float)k / (float)(n - 1) : axis;
        const sim_hit_t h = sim_raycast(w, sx, sy, a, p->us_max_m + 0.5f);
        if (h.ob < 0)
            continue;
        if (k == n / 2)
            inf.true_m = h.dist;
        const sim_obstacle_t *o = &w->ob[h.ob];
        const bool thin = o->kind == OB_CIRCLE && 2.0f * o->r < p->us_thin_diam_m;
        if (p->us_thin_miss && thin && h.dist > p->us_thin_range_m) {
            inf.rays_missed++;
            continue;
        }
        if (p->us_specular_miss && o->smooth && h.incidence_deg > p->us_specular_deg) {
            inf.rays_missed++;
            continue;
        }
        if (h.dist < best) {
            best = h.dist;
            inf.echo_ob = h.ob;
        }
    }

    uint32_t echo_us;
    if (best > p->us_max_m) {
        inf.echo    = false;
        inf.echo_ob = -1;
        echo_us  = NO_ECHO_US;
    } else {
        float d = best + sim_rng_range(&w->rng, -p->us_noise_m, p->us_noise_m);
        if (d < p->us_min_m)
            d = p->us_min_m;
        inf.echo   = true;
        inf.meas_m = d;
        echo_us    = (uint32_t)(2.0f * d / SPEED_OF_SOUND * 1e6f + 0.5f);
    }
    if (info) *info = inf;
    return echo_us;
}

/* ====================================================================== */
/* Ground-truth helpers                                                   */
/* ====================================================================== */

float sim_front_gap(const sim_world_t *w)
{
    const float hl = w->p.length_m / 2, hw = w->p.width_m / 2;
    float best = INFINITY;
    for (int i = 0; i < w->n_ob; i++) {
        const sim_obstacle_t *o = &w->ob[i];
        if (o->kind == OB_CIRCLE) {
            float lx, ly;
            to_local(o->cx, o->cy, w->x, w->y, w->yaw, &lx, &ly);
            const float off = fabsf(ly) - hw;
            if (off >= o->r || lx < 0.0f)
                continue;
            const float g = lx - (off > 0.0f ? sqrtf(o->r * o->r - off * off) : o->r) - hl;
            if (g < best) best = g;
        } else {
            float ax, ay, bx, by;
            to_local(o->ax, o->ay, w->x, w->y, w->yaw, &ax, &ay);
            to_local(o->bx, o->by, w->x, w->y, w->yaw, &bx, &by);
            /* clip the segment to the corridor |y| <= hw, take min x */
            float t0 = 0.0f, t1 = 1.0f;
            const float dy = by - ay;
            if (fabsf(dy) < 1e-9f) {
                if (fabsf(ay) > hw) continue;
            } else {
                float ta = (-hw - ay) / dy, tb = (hw - ay) / dy;
                if (ta > tb) { const float t = ta; ta = tb; tb = t; }
                if (ta > t0) t0 = ta;
                if (tb < t1) t1 = tb;
                if (t0 > t1) continue;
            }
            const float x0 = ax + t0 * (bx - ax), x1 = ax + t1 * (bx - ax);
            const float xm = x0 < x1 ? x0 : x1;
            const float xM = x0 < x1 ? x1 : x0;
            if (xM < hl - 0.01f)
                continue;                        /* behind the front */
            const float g = (xm > hl ? xm : hl) - hl;
            if (g < best) best = g;
        }
    }
    return best;
}

float sim_clearance(const sim_world_t *w)
{
    const float hl = w->p.length_m / 2, hw = w->p.width_m / 2;
    float best = INFINITY;
    for (int i = 0; i < w->n_ob; i++) {
        const float d = ob_box_dist(&w->ob[i], w->x, w->y, w->yaw, -hl, hl, -hw, hw);
        if (d < best)
            best = d;
    }
    return best;
}
