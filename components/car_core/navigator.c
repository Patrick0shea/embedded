/*
 * Command handling and on-board mission scripts. See navigator.h.
 */
#include "navigator.h"

#include <math.h>
#include <string.h>

#define STOPPED_MPS     0.02f
#define SETTLE_US       300000     /* must be still this long to count   */
#define TURN_TOL_RAD    DEG2RAD(2.0f)
#define TURN_RATE_TOL   DEG2RAD(5.0f)
#define TURN_TIMEOUT_US 5000000

void nav_init(navigator_t *n)
{
    memset(n, 0, sizeof *n);
    n->mode = NAV_IDLE;
    n->leg  = -1;
}

static void add_leg(navigator_t *n, leg_type_t t, float speed, float value)
{
    if (n->n_legs < NAV_MAX_LEGS)
        n->legs[n->n_legs++] = (nav_leg_t){ .type = t, .speed = speed, .value = value };
}

static void start_mission(navigator_t *n)
{
    n->mode        = NAV_MISSION;
    n->leg         = 0;
    n->leg_started = false;
    n->settling    = false;
    n->done        = false;
    n->aborted     = false;
    n->base_yaw    = NAN;        /* captured at the first step */
}

void nav_command(navigator_t *n, const nav_cmd_t *cmd,
                 const estimator_t *e, int64_t now_us)
{
    if (cmd->type != NAV_CMD_STOP &&
        (!isfinite(cmd->speed) || !isfinite(cmd->heading) || !isfinite(cmd->value)))
        return;

    n->t_last_cmd = now_us;
    n->last_seq   = cmd->seq;

    switch (cmd->type) {
    case NAV_CMD_STOP:
        n->mode   = NAV_IDLE;
        n->v_sp   = 0.0f;
        n->yaw_sp = e->yaw;
        break;

    case NAV_CMD_DRIVE:
        n->mode   = NAV_REMOTE;
        n->v_sp   = cmd->speed;
        n->yaw_sp = cmd->mode == HEADING_ABS ? cmd->heading
                                             : e->yaw + cmd->heading;
        n->hold   = true;
        break;

    case NAV_CMD_MISSION_SQUARE: {
        /* four sides with left turns, then straight on until blocked */
        const float side = cmd->value > 0.0f ? cmd->value : 1.0f;
        n->n_legs = 0;
        for (int i = 0; i < 4; i++) {
            add_leg(n, LEG_DRIVE, cmd->speed, side);
            add_leg(n, LEG_TURN, 0.0f, (float)M_PI / 2.0f);
        }
        add_leg(n, LEG_UNTIL_BLOCKED, cmd->speed, 0.0f);
        start_mission(n);
        break;
    }

    case NAV_CMD_DRIVE_STRAIGHT:
        n->n_legs = 0;
        add_leg(n, LEG_DRIVE, cmd->speed, cmd->value);
        start_mission(n);
        break;

    case NAV_CMD_DRIVE_UNTIL_BLOCKED:
        n->n_legs = 0;
        add_leg(n, LEG_UNTIL_BLOCKED, cmd->speed, 0.0f);
        start_mission(n);
        break;
    }
}

bool nav_remote_stale(const navigator_t *n, const car_config_t *c,
                      int64_t now_us)
{
    return n->mode == NAV_REMOTE &&
           now_us - n->t_last_cmd > (int64_t)(c->cmd_timeout_s * 1e6f);
}

/* Has `cond` held continuously for SETTLE_US? */
static bool held(navigator_t *n, bool cond, int64_t now_us)
{
    if (!cond) {
        n->still_since = now_us;
        return false;
    }
    return now_us - n->still_since >= SETTLE_US;
}

static void next_leg(navigator_t *n, int64_t now_us)
{
    n->leg++;
    n->leg_started = false;
    n->settling    = false;
    n->still_since = now_us;
    if (n->leg >= n->n_legs) {
        n->done = true;
        n->mode = NAV_IDLE;
        n->v_sp = 0.0f;
    }
}

static void mission_step(navigator_t *n, const estimator_t *e,
                         safety_reason_t reason, float v_allowed,
                         int64_t now_us)
{
    if (isnan(n->base_yaw))
        n->base_yaw = e->yaw;

    if (reason == SAFE_BUMPER) {                 /* hit something: abort */
        n->aborted = true;
        n->leg     = n->n_legs;
        next_leg(n, now_us);
        return;
    }

    const nav_leg_t *L = &n->legs[n->leg];
    if (!n->leg_started) {
        n->leg_started = true;
        n->leg_dist0   = e->dist;
        n->leg_t0      = now_us;
        n->still_since = now_us;
        if (L->type == LEG_TURN)
            n->base_yaw += L->value;
    }

    n->hold   = true;
    n->yaw_sp = n->base_yaw;

    if (n->settling) {                          /* wait until stopped */
        n->v_sp = 0.0f;
        if (held(n, fabsf(e->v) < STOPPED_MPS, now_us))
            next_leg(n, now_us);
        return;
    }

    switch (L->type) {
    case LEG_DRIVE:
        n->v_sp = L->speed;
        /* stop early by the distance the motor lag will still carry us */
        if (e->dist - n->leg_dist0 >= L->value - fabsf(e->v) * 0.05f) {
            n->settling    = true;
            n->still_since = now_us;
            n->v_sp        = 0.0f;
        }
        break;

    case LEG_TURN: {
        n->v_sp = 0.0f;
        const bool on = fabsf(wrap_pi(n->yaw_sp - e->yaw)) < TURN_TOL_RAD &&
                        fabsf(e->yaw_rate) < TURN_RATE_TOL;
        if (held(n, on, now_us) || now_us - n->leg_t0 > TURN_TIMEOUT_US)
            next_leg(n, now_us);
        break;
    }

    case LEG_UNTIL_BLOCKED:
        n->v_sp = L->speed;
        if (held(n, v_allowed < STOPPED_MPS && fabsf(e->v) < STOPPED_MPS, now_us))
            next_leg(n, now_us);
        break;
    }
}

void nav_step(navigator_t *n, const car_config_t *c, const estimator_t *e,
              safety_reason_t reason, float v_allowed, int64_t now_us)
{
    (void)c;
    switch (n->mode) {
    case NAV_IDLE:
        n->v_sp = 0.0f;
        n->hold = true;
        if (isnan(n->yaw_sp))
            n->yaw_sp = e->yaw;
        break;
    case NAV_REMOTE:
        /* set-points come from nav_command; nothing to do per tick */
        break;
    case NAV_MISSION:
        mission_step(n, e, reason, v_allowed, now_us);
        break;
    }
}
