/*
 * Host unit test for car_config_default(). Pure C, no ESP-IDF: build with
 *   gcc -I ../include test_car_config.c ../car_config.c -lm -o /tmp/t && /tmp/t
 */
#include <math.h>
#include <stdio.h>

#include "car_config.h"
#include "car_types.h"

static int failures;

#define CLOSE(a, b) (fabsf((float)(a) - (float)(b)) < 1e-6f)
#define CHECK(cond)                                              \
    do {                                                         \
        if (!(cond)) {                                           \
            printf("FAIL line %d: %s\n", __LINE__, #cond);       \
            failures++;                                          \
        }                                                        \
    } while (0)

int main(void)
{
    car_config_t c;
    car_config_default(&c);

    /* a few representative scalar defaults */
    CHECK(CLOSE(c.control_period_s, 0.010f));
    CHECK(CLOSE(c.ranging_period_s, 0.060f));
    CHECK(CLOSE(c.v_max, 0.70f));
    CHECK(CLOSE(c.governor_factor, 0.85f));

    /* flags */
    CHECK(c.use_gyro == true);
    CHECK(c.ebrake_enabled == true);
    CHECK(c.governor_enabled == true);

    /* no sweep by default: ultrasonic fixed forward */
    CHECK(c.sweep_n == 1);
    CHECK(CLOSE(c.sweep_deg[0], 0.0f));

    /* derived geometry is computed, not hand-typed */
    CHECK(CLOSE(c.half_width_m, 0.145f / 2.0f));
    CHECK(CLOSE(c.us_cone_half_rad, DEG2RAD(7.5f)));

    if (failures == 0) {
        printf("PASS: all checks passed\n");
        return 0;
    }
    printf("%d check(s) failed\n", failures);
    return 1;
}
