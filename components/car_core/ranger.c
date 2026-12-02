/*
 * Sweep schedule, servo position model and echo conversion. See ranger.h.
 */
#include "ranger.h"

#define MIN_RANGE_M 0.02f

void ranger_init(ranger_t *r, const car_config_t *cfg)
{
    r->cfg      = cfg;
    r->idx      = 0;
    r->from_deg = ranger_target_deg(r);   /* assume it starts in place */
    r->t_cmd_us = 0;
}

float ranger_target_deg(const ranger_t *r)
{
    return r->cfg->sweep_n > 0 ? r->cfg->sweep_deg[r->idx] : 0.0f;
}

float ranger_pan_at(const ranger_t *r, int64_t t_us)
{
    const float target = ranger_target_deg(r);
    const float moved  = r->cfg->servo_rate_dps * (float)(t_us - r->t_cmd_us) * 1e-6f;
    const float diff   = target - r->from_deg;
    if (diff >= 0.0f)
        return moved >= diff ? target : r->from_deg + moved;
    return -moved <= diff ? target : r->from_deg - moved;
}

void ranger_advance(ranger_t *r, int64_t now_us)
{
    r->from_deg = ranger_pan_at(r, now_us);   /* where it is right now */
    r->t_cmd_us = now_us;
    if (r->cfg->sweep_n > 0)
        r->idx = (r->idx + 1) % r->cfg->sweep_n;
}

float ranger_echo_to_m(uint32_t echo_us)
{
    return (float)echo_us * 1e-6f * SPEED_OF_SOUND_MPS * 0.5f;
}

range_reading_t ranger_reading(const ranger_t *r, int64_t t_trig_us,
                               uint32_t echo_us)
{
    float d = ranger_echo_to_m(echo_us);
    /* HC-SR04 holds echo high ~38 ms when nothing returns: anything beyond
     * the rated range is "no echo" rather than a distance. */
    const bool echo = echo_us > 0 && d <= r->cfg->us_max_m;
    if (d < MIN_RANGE_M)
        d = MIN_RANGE_M;
    return (range_reading_t){
        .t_us    = t_trig_us,
        .pan_rad = DEG2RAD(ranger_pan_at(r, t_trig_us)),
        .dist_m  = d,
        .echo    = echo,
        .echo_us = echo_us,
    };
}
