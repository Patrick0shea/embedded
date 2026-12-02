/*
 * Default firmware configuration and derived timing quantities.
 */
#include "car_config.h"

#include <math.h>

#include "car_types.h"

#define SPEED_OF_SOUND 343.0f

void car_config_default(car_config_t *c)
{
    *c = (car_config_t){
        .control_period_s = 0.010f,
        .ranging_period_s = 0.060f,
        .echo_timeout_s   = 0.015f,

        .v_max            = 0.70f,    /* 65 mm wheel, ~200 rpm @ 6 V       */
        .tau_motor_s      = 0.15f,
        .brake_decel      = 2.0f,
        .half_width_m     = 0.145f / 2.0f,
        .front_m          = 0.263f / 2.0f,
        .sensor_x_m       = 0.263f / 2.0f,
        .us_cone_half_rad = DEG2RAD(7.5f),
        .us_max_m         = 4.0f,

        .use_gyro         = true,
        .gyro_calibrate   = true,
        .calib_time_s     = 2.0f,
        .kp               = 0.60f,
        .ki               = 0.40f,
        .kd               = 0.04f,
        .i_limit          = 0.15f,
        .i_zone_rad       = DEG2RAD(15.0f),
        .u_drive_max      = 0.35f,
        .u_turn_max       = 0.45f,
        .v_reverse_max    = 0.15f,

        .ebrake_enabled   = true,
        .governor_enabled = true,
        .governor_factor  = 0.85f,
        .margin_m         = 0.08f,
        .lateral_margin_m = 0.02f,
        .range_memory_s   = 2.0f,
        .cmd_timeout_s    = 0.5f,

        .sweep_n          = 1,
        .sweep_deg        = { 0.0f },
        .servo_rate_dps   = 600.0f,
    };
}

void car_config_sweep(car_config_t *c, int pattern)
{
    static const float amp[] = { 0.0f, 30.0f, 15.0f, 20.0f };
    if (pattern <= 0 || pattern >= (int)(sizeof amp / sizeof amp[0])) {
        c->sweep_n = 1;
        c->sweep_deg[0] = 0.0f;
        return;
    }
    const float a = amp[pattern];
    c->sweep_n = 4;
    c->sweep_deg[0] = 0.0f;
    c->sweep_deg[1] = a;
    c->sweep_deg[2] = 0.0f;
    c->sweep_deg[3] = -a;
}

float car_config_listen_range(const car_config_t *c)
{
    const float r = c->echo_timeout_s * SPEED_OF_SOUND * 0.5f;
    return r < c->us_max_m ? r : c->us_max_m;
}

/* Does a reading taken at `deg` cover the straight-ahead direction? */
static bool looks_forward(const car_config_t *c, float deg)
{
    return fabsf(DEG2RAD(deg)) <= c->us_cone_half_rad;
}

float car_config_reaction_time(const car_config_t *c, float dist_m)
{
    /* Largest number of sweep slots between consecutive forward-looking
     * readings, including the wrap from the end of the pattern back to
     * its start. A pattern that never looks ahead gets a huge value. */
    int worst = 1000, maxgap = 0, last = -1, first = -1;
    for (int k = 0; k < c->sweep_n; k++) {
        if (!looks_forward(c, c->sweep_deg[k]))
            continue;
        if (first < 0)
            first = k;
        if (last >= 0 && k - last > maxgap)
            maxgap = k - last;
        last = k;
    }
    if (first >= 0) {
        const int wrap = first + c->sweep_n - last;
        worst = wrap > maxgap ? wrap : maxgap;
    }

    const float revisit = (float)worst * c->ranging_period_s;
    const float echo    = 2.0f * dist_m / SPEED_OF_SOUND;
    return revisit + echo + c->control_period_s;
}
