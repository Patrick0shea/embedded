/*
 * Host unit tests for bumper latch reset behaviour.
 */
#include <stdio.h>

#include "car_app.h"
#include "car_config.h"
#include "car_types.h"

static int failures;

#define CHECK(cond)                                              \
    do {                                                         \
        if (!(cond)) {                                           \
            printf("FAIL line %d: %s\n", __LINE__, #cond);       \
            failures++;                                          \
        }                                                        \
    } while (0)

static void init_running_app(car_app_t *a)
{
    car_config_t c;
    car_config_default(&c);
    c.gyro_calibrate = false;
    app_init(a, &c);
}

static void trigger_bumper_and_release(car_app_t *a, int64_t *t)
{
    const nav_cmd_t drive = {
        .type  = NAV_CMD_DRIVE,
        .mode  = HEADING_REL,
        .speed = 0.4f,
    };
    app_on_command(a, &drive, *t);
    motor_cmd_t out = app_control_step(a, *t += 10000, 0.0f, 0);
    CHECK(out.left > 0.0f && out.right > 0.0f);

    /* bumper closes */
    out = app_control_step(a, *t += 10000, 0.0f, 1);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(a)->reason == SAFE_BUMPER);

    /* bumper switch reopens after bounce */
    out = app_control_step(a, *t += 10000, 0.0f, 0);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(a)->reason == SAFE_BUMPER);
}

static void test_non_stop_commands_keep_latch(void)
{
    car_app_t a;
    init_running_app(&a);
    int64_t t = 0;

    trigger_bumper_and_release(&a, &t);

    /* streamed forward DRIVE must not release the latch */
    const nav_cmd_t fwd = {
        .type  = NAV_CMD_DRIVE,
        .mode  = HEADING_REL,
        .speed = 0.4f,
    };
    app_on_command(&a, &fwd, t);
    motor_cmd_t out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(&a)->reason == SAFE_BUMPER);

    /* reverse DRIVE must not release the latch either */
    const nav_cmd_t rev = {
        .type  = NAV_CMD_DRIVE,
        .mode  = HEADING_REL,
        .speed = -0.2f,
    };
    app_on_command(&a, &rev, t);
    out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(&a)->reason == SAFE_BUMPER);

    /* unknown command type must not release the latch */
    const nav_cmd_t unknown = { .type = (nav_cmd_type_t)200 };
    app_on_command(&a, &unknown, t);
    out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(&a)->reason == SAFE_BUMPER);

    /* mission command without prior STOP must not release the latch */
    const nav_cmd_t mission = {
        .type  = NAV_CMD_DRIVE_STRAIGHT,
        .speed = 0.3f,
        .value = 1.0f,
    };
    app_on_command(&a, &mission, t);
    out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(&a)->reason == SAFE_BUMPER);
}

static void test_stop_clears_latch_for_drive(void)
{
    car_app_t a;
    init_running_app(&a);
    int64_t t = 0;

    trigger_bumper_and_release(&a, &t);

    const nav_cmd_t stop = { .type = NAV_CMD_STOP };
    app_on_command(&a, &stop, t);

    const nav_cmd_t drive = {
        .type  = NAV_CMD_DRIVE,
        .mode  = HEADING_REL,
        .speed = 0.4f,
    };
    app_on_command(&a, &drive, t);
    motor_cmd_t out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(out.left > 0.0f && out.right > 0.0f);
    CHECK(app_status(&a)->reason == SAFE_OK);
}

static void test_stop_then_mission_does_not_abort(void)
{
    car_app_t a;
    init_running_app(&a);
    int64_t t = 0;

    trigger_bumper_and_release(&a, &t);

    /* STOP and mission arrive before the next control tick */
    const nav_cmd_t stop = { .type = NAV_CMD_STOP };
    app_on_command(&a, &stop, t);

    const nav_cmd_t mission = {
        .type  = NAV_CMD_DRIVE_STRAIGHT,
        .speed = 0.3f,
        .value = 1.0f,
    };
    app_on_command(&a, &mission, t);

    motor_cmd_t out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(a.nav.mode == NAV_MISSION);
    CHECK(!a.nav.aborted);
    CHECK(!a.nav.done);
    CHECK(out.left > 0.0f && out.right > 0.0f);
    CHECK(app_status(&a)->reason == SAFE_OK);
}

static void test_stop_during_calibration_keeps_calibrating_reason(void)
{
    car_config_t c;
    car_config_default(&c);
    c.gyro_calibrate = true;
    car_app_t a;
    app_init(&a, &c);

    int64_t t = 0;
    motor_cmd_t out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(&a)->reason == SAFE_CALIBRATING);

    const nav_cmd_t stop = { .type = NAV_CMD_STOP };
    app_on_command(&a, &stop, t);
    CHECK(a.safety.reason == SAFE_CALIBRATING);

    out = app_control_step(&a, t += 10000, 0.0f, 0);
    CHECK(out.left == 0.0f && out.right == 0.0f);
    CHECK(app_status(&a)->reason == SAFE_CALIBRATING);
}

int main(void)
{
    test_non_stop_commands_keep_latch();
    test_stop_clears_latch_for_drive();
    test_stop_then_mission_does_not_abort();
    test_stop_during_calibration_keeps_calibrating_reason();

    if (failures == 0) {
        printf("PASS: all checks passed\n");
        return 0;
    }
    printf("%d check(s) failed\n", failures);
    return 1;
}
