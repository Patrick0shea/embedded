/*
 * Host unit tests for wrap_pi() and non-finite command rejection.
 */
#include <math.h>
#include <stdio.h>

#include "car_app.h"
#include "car_config.h"
#include "car_types.h"
#include "estimator.h"

static int failures;

#define CLOSE(a, b) (fabsf((float)(a) - (float)(b)) < 1e-5f)
#define CHECK(cond)                                              \
    do {                                                         \
        if (!(cond)) {                                           \
            printf("FAIL line %d: %s\n", __LINE__, #cond);       \
            failures++;                                          \
        }                                                        \
    } while (0)

static void test_wrap_pi_normal_angles(void)
{
    const float pi = (float)M_PI;

    CHECK(CLOSE(wrap_pi(0.0f), 0.0f));
    CHECK(CLOSE(wrap_pi(pi), pi));
    CHECK(CLOSE(wrap_pi(-pi), pi));
    CHECK(CLOSE(wrap_pi(2.0f * pi), 0.0f));
    CHECK(CLOSE(wrap_pi(-2.0f * pi), 0.0f));
    CHECK(CLOSE(wrap_pi(3.0f * pi), pi));
    CHECK(CLOSE(wrap_pi(2.5f * pi), 0.5f * pi));
    CHECK(CLOSE(wrap_pi(-2.5f * pi), -0.5f * pi));
    CHECK(CLOSE(wrap_pi(-0.5f * pi), -0.5f * pi));
    CHECK(CLOSE(wrap_pi(1.5f * pi), -0.5f * pi));
    CHECK(CLOSE(wrap_pi(-1.5f * pi), 0.5f * pi));
}

static void test_wrap_pi_extreme_and_non_finite(void)
{
    const float pi = (float)M_PI;

    CHECK(wrap_pi(INFINITY) == 0.0f);
    CHECK(wrap_pi(-INFINITY) == 0.0f);
    CHECK(wrap_pi(NAN) == 0.0f);

    const float pos_huge = wrap_pi(1e30f);
    CHECK(isfinite(pos_huge) && pos_huge > -pi && pos_huge <= pi);

    const float neg_huge = wrap_pi(-1e30f);
    CHECK(isfinite(neg_huge) && neg_huge > -pi && neg_huge <= pi);
}

static void test_nav_command_rejects_non_finite(void)
{
    car_config_t c;
    car_config_default(&c);
    c.gyro_calibrate = false;

    car_app_t a;
    app_init(&a, &c);

    int64_t t = 100000;
    const nav_cmd_t valid = {
        .type    = NAV_CMD_DRIVE,
        .mode    = HEADING_ABS,
        .speed   = 0.3f,
        .heading = 0.5f,
        .seq     = 1,
    };
    app_on_command(&a, &valid, t);
    motor_cmd_t out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(isfinite(out.left) && isfinite(out.right));
    CHECK(CLOSE(a.nav.v_sp, 0.3f));
    CHECK(CLOSE(a.nav.yaw_sp, 0.5f));
    CHECK(a.nav.t_last_cmd == 100000);
    CHECK(a.nav.last_seq == 1);

    /* infinite heading must be ignored and must not hang ctl_step */
    const nav_cmd_t inf_heading = {
        .type    = NAV_CMD_DRIVE,
        .mode    = HEADING_ABS,
        .speed   = 0.3f,
        .heading = INFINITY,
        .seq     = 2,
    };
    app_on_command(&a, &inf_heading, t += 100000);
    out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(isfinite(out.left) && isfinite(out.right));
    CHECK(CLOSE(a.nav.yaw_sp, 0.5f));
    CHECK(a.nav.t_last_cmd == 100000);
    CHECK(a.nav.last_seq == 1);

    /* NaN speed must be ignored */
    const nav_cmd_t nan_speed = {
        .type    = NAV_CMD_DRIVE,
        .mode    = HEADING_REL,
        .speed   = NAN,
        .heading = 0.0f,
        .seq     = 3,
    };
    app_on_command(&a, &nan_speed, t += 100000);
    out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(isfinite(out.left) && isfinite(out.right));
    CHECK(CLOSE(a.nav.v_sp, 0.3f));
    CHECK(a.nav.t_last_cmd == 100000);
    CHECK(a.nav.last_seq == 1);

    /* non-finite mission parameters must be ignored */
    const nav_cmd_t nan_straight = {
        .type  = NAV_CMD_DRIVE_STRAIGHT,
        .speed = 0.3f,
        .value = NAN,
        .seq   = 4,
    };
    app_on_command(&a, &nan_straight, t += 100000);
    CHECK(a.nav.mode == NAV_REMOTE);
    CHECK(a.nav.t_last_cmd == 100000);

    const nav_cmd_t inf_square = {
        .type  = NAV_CMD_MISSION_SQUARE,
        .speed = 0.3f,
        .value = -INFINITY,
        .seq   = 5,
    };
    app_on_command(&a, &inf_square, t += 100000);
    CHECK(a.nav.mode == NAV_REMOTE);
    CHECK(a.nav.t_last_cmd == 100000);

    /* garbage packets must not keep the remote-command watchdog alive */
    t = 100000 + (int64_t)(c.cmd_timeout_s * 1e6f) + 10000;
    app_on_command(&a, &inf_heading, t);
    out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(&a)->reason == SAFE_STALE_CMD);

    /* STOP must always be accepted even if unused fields are non-finite */
    const nav_cmd_t stop_dirty = {
        .type    = NAV_CMD_STOP,
        .speed   = NAN,
        .heading = INFINITY,
        .value   = -INFINITY,
        .seq     = 6,
    };
    app_on_command(&a, &stop_dirty, t);
    CHECK(a.nav.mode == NAV_IDLE);
    CHECK(a.nav.v_sp == 0.0f);
    CHECK(a.nav.last_seq == 6);
}

int main(void)
{
    test_wrap_pi_normal_angles();
    test_wrap_pi_extreme_and_non_finite();
    test_nav_command_rejects_non_finite();

    if (failures == 0) {
        printf("PASS: all checks passed\n");
        return 0;
    }
    printf("%d check(s) failed\n", failures);
    return 1;
}
