/*
 * Bench self-test and parameter measurement. See selftest.h.
 *
 * Each test prints PASS / FAIL / CHECK (needs a human judgement) and a
 * hint when something is wrong. Everything goes through the HAL, so this
 * also proves the HAL wiring before the full firmware is run.
 */
#include "selftest.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "car_config.h"
#include "control.h"
#include "estimator.h"
#include "hal.h"
#include "ranger.h"

#ifdef CAR_SIM
#define AUTO 1           /* no human in QEMU: default answers, no waiting */
#else
#define AUTO 0
#endif

#define MAX_SAMPLES 160

/* ====================================================================== */
/* Console helpers                                                        */
/* ====================================================================== */

static int s_pass, s_fail, s_check;

static void result(const char *what, int ok, const char *hint)
{
    const char *tag = ok > 0 ? "PASS" : ok == 0 ? "FAIL" : "CHECK";
    if (ok > 0) s_pass++; else if (ok == 0) s_fail++; else s_check++;
    printf("  [%s] %s\n", tag, what);
    if (ok <= 0 && hint)
        printf("         -> %s\n", hint);
}

/* Blocking line read from the USB console (polls; console is non-blocking). */
static void read_line(char *buf, int n)
{
    int len = 0;
    for (;;) {
        const int c = getchar();
        if (c == EOF) {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (len == 0 && c == '\n')
                continue;               /* swallow the LF of a CRLF */
            break;
        }
        if (len < n - 1)
            buf[len++] = (char)c;
    }
    buf[len] = '\0';
}

static void wait_enter(const char *msg)
{
    printf("\n>> %s\n   press Enter when ready", msg);
    if (AUTO) {
        printf(" (auto: simulated car)\n");
        vTaskDelay(pdMS_TO_TICKS(300));
        return;
    }
    printf("\n");
    fflush(stdout);
    char b[8];
    read_line(b, sizeof b);
}

static bool ask(const char *question)
{
    printf("   ?? %s [y/n] ", question);
    if (AUTO) {
        printf("y (auto)\n");
        return true;
    }
    fflush(stdout);
    char b[8];
    read_line(b, sizeof b);
    printf("%s\n", b);
    return b[0] == 'y' || b[0] == 'Y';
}

static float now_s(void)
{
    return (float)esp_timer_get_time() * 1e-6f;
}

/* ====================================================================== */
/* Sensors                                                                */
/* ====================================================================== */

static SemaphoreHandle_t s_echo_sem;
static volatile int64_t  s_echo_rise, s_echo_width;
static volatile bool     s_bumped;

static void IRAM_ATTR echo_isr(int level, int64_t t_us, void *arg)
{
    if (level) {
        s_echo_rise = t_us;
        return;
    }
    s_echo_width = t_us - s_echo_rise;
    BaseType_t hp = pdFALSE;
    xSemaphoreGiveFromISR(s_echo_sem, &hp);
    portYIELD_FROM_ISR(hp);
}

static void IRAM_ATTR bumper_isr(void *arg)
{
    s_bumped = true;
}

/* Non-blocking ranging state machine, stepped every loop iteration. One
 * shared instance, so the 60 ms HC-SR04 spacing holds across tests. */
typedef struct {
    bool    busy;
    int64_t t_trig;
    int64_t next;
} pinger_t;

static pinger_t s_ping;

/* Returns true when a reading completed; *d = metres or NAN (no echo). */
static bool ping_step(pinger_t *p, float *d)
{
    const int64_t t = esp_timer_get_time();
    if (!p->busy) {
        if (t < p->next)
            return false;
        xSemaphoreTake(s_echo_sem, 0);              /* drop a stale edge */
        p->t_trig = t;
        p->next   = t + 60000;                       /* HC-SR04 >= 60 ms  */
        p->busy   = true;
        hal_ultrasonic_trigger();
        return false;
    }
    if (xSemaphoreTake(s_echo_sem, 0) == pdTRUE) {
        p->busy = false;
        const uint32_t w = (uint32_t)s_echo_width;
        *d = w > 23500 ? NAN : ranger_echo_to_m(w);  /* > 4 m: no object */
        return true;
    }
    if (t - p->t_trig > 40000) {                     /* no echo at all    */
        p->busy = false;
        *d = NAN;
        return true;
    }
    return false;
}

/* One blocking reading (waits for the 60 ms slot). */
static float range_once(void)
{
    float d = NAN;
    while (!ping_step(&s_ping, &d))
        vTaskDelay(1);
    return d;
}

/* Gyro mean and standard deviation over `ms`. */
static void gyro_stats(int ms, float *mean, float *sd)
{
    double s = 0, s2 = 0;
    int n = 0;
    for (int t = 0; t < ms; t += 10, n++) {
        const double g = hal_gyro_yaw_dps();
        s += g; s2 += g * g;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    *mean = (float)(s / n);
    *sd = (float)sqrt(fmax(0.0, s2 / n - (s / n) * (s / n)));
}

static int cmp_float(const void *a, const void *b)
{
    const float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* Least-squares line y = a + b x. */
static void fit_line(const float *x, const float *y, int n, float *a, float *b)
{
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < n; i++) {
        sx += x[i]; sy += y[i]; sxx += (double)x[i] * x[i]; sxy += (double)x[i] * y[i];
    }
    const double den = n * sxx - sx * sx;
    *b = den != 0 ? (float)((n * sxy - sx * sy) / den) : 0.0f;
    *a = (float)((sy - *b * sx) / n);
}

/* ====================================================================== */
/* Tests                                                                  */
/* ====================================================================== */

static void t_info(void)
{
    printf("\n== 1. power and parts ==\n");
    const float v = hal_battery_volts();
    printf("  battery: %.2f V   gyro: %s   reset reason: %d\n",
           (double)v, hal_imu_name(), (int)esp_reset_reason());
    if (isnan(v))
        result("battery voltage readable", -1, "ADC not available");
    else
        result("battery 6.4 .. 8.6 V (2S Li-ion)", v > 6.4f && v < 8.6f,
               "check the pack is charged and the A3 divider ratio (BATT_DIVIDER)");
    result("gyro found on I2C", strcmp(hal_imu_name(), "none") != 0,
           "check SDA/SCL wiring, 3.3 V on the gyro, pull-ups (hardware.md)");
    result("not reset by brown-out", esp_reset_reason() != ESP_RST_BROWNOUT,
           "supply sagged: add bulk capacitor, check the 5 V feed (hardware.md)");
}

static void t_gyro(void)
{
    printf("\n== 2. gyro at rest ==\n");
    wait_enter("leave the car completely still");
    float m, sd;
    gyro_stats(3000, &m, &sd);
    printf("  bias %.2f deg/s, noise %.3f deg/s (1 sigma)\n", (double)m, (double)sd);
    result("bias below 5 deg/s", fabsf(m) < 5.0f, "gyro loose, or wrong scale");
    result("noise below 0.5 deg/s", sd < 0.5f, "motor/servo vibration or a bad I2C link");
}

static void t_ultrasonic(void)
{
    printf("\n== 3. ultrasonic ==\n");
    wait_enter("put a flat object (box, wall) 20..100 cm in front of the sensor");
    float d[30];
    int n = 0;
    for (int i = 0; i < 30; i++) {
        const float r = range_once();
        if (!isnan(r))
            d[n++] = r;
    }
    if (n == 0) {
        result("echo received", 0, "no echo at all: check TRIG/ECHO wiring and the divider");
        return;
    }
    qsort(d, n, sizeof d[0], cmp_float);
    printf("  %d/30 valid, min %.3f  median %.3f  max %.3f m\n", n,
           (double)d[0], (double)d[n / 2], (double)d[n - 1]);
    result(">= 27 of 30 readings valid", n >= 27, "weak echo: aim square-on at a hard surface");
    result("spread <= 3 cm", d[n - 1] - d[0] <= 0.03f, "noisy: check the divider and ground");
}

static void t_servo(void)
{
    printf("\n== 4. pan servo ==\n");
    static const float ang[] = { 0, 45, -45, 90, -90, 0 };
    for (size_t i = 0; i < sizeof ang / sizeof ang[0]; i++) {
        hal_pan_set_deg(ang[i]);
        vTaskDelay(pdMS_TO_TICKS(500));
        printf("  pan %+4.0f deg: range %.3f m\n", (double)ang[i], (double)range_once());
    }
    hal_pan_set_deg(45);
    vTaskDelay(pdMS_TO_TICKS(500));
    result("+45 deg points the sensor to the car's LEFT",
           ask("is the sensor now pointing to the car's LEFT?") ? 1 : 0,
           "set SERVO_SIGN to -1.0f in hal_board.c");
    hal_pan_set_deg(0);
}

static void t_bumpers(void)
{
    printf("\n== 5. bumpers ==\n");
    if (AUTO) {
        result("bumpers (needs a human: skipped in simulation)", -1, NULL);
        return;
    }
    static const struct { uint8_t bit; const char *name; } sw[] = {
        { HAL_BUMPER_LEFT, "LEFT" }, { HAL_BUMPER_RIGHT, "RIGHT" },
    };
    for (int i = 0; i < 2; i++) {
        s_bumped = false;
        printf(">> press and hold the %s bumper (10 s)\n", sw[i].name);
        bool ok = false;
        for (int t = 0; t < 1000 && !ok; t++) {
            ok = (hal_bumper_read() & sw[i].bit) && s_bumped;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        char what[48];
        snprintf(what, sizeof what, "%s bumper read + interrupt", sw[i].name);
        result(what, ok, "check the switch goes to GND and the pin in hal_board.c");
    }
}

static void t_motors_air(void)
{
    printf("\n== 6. motors, wheels off the ground ==\n");
    wait_enter("lift the car so NO wheel touches anything");
    static const struct { float l, r; const char *q; } step[] = {
        {  0.5f, 0.0f, "did the LEFT wheels spin FORWARD?" },
        { -0.5f, 0.0f, "did the LEFT wheels spin BACKWARD?" },
        { 0.0f,  0.5f, "did the RIGHT wheels spin FORWARD?" },
        { 0.0f, -0.5f, "did the RIGHT wheels spin BACKWARD?" },
    };
    for (int i = 0; i < 4; i++) {
        hal_motor_set(step[i].l, step[i].r);
        vTaskDelay(pdMS_TO_TICKS(1000));
        hal_motor_set(0, 0);
        vTaskDelay(pdMS_TO_TICKS(300));
        result(step[i].q, ask(step[i].q) ? 1 : 0,
               i < 2 ? "left: swap motor wires, or invert DIR (hardware.md)"
                     : "right: swap motor wires, or invert DIR (hardware.md)");
    }
}

static void t_spin_floor(void)
{
    printf("\n== 7. spin on the floor: motors + gyro sign together ==\n");
    wait_enter("put the car on the floor with 30 cm clear all around");
    float bias, sd;
    gyro_stats(1000, &bias, &sd);
    float yaw = 0;
    for (int t = 0; t < 2000; t += 10) {
        hal_motor_set(t < 800 ? -0.5f : 0.0f, t < 800 ? 0.5f : 0.0f);   /* left turn */
        yaw += (hal_gyro_yaw_dps() - bias) * 0.01f;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    hal_motor_set(0, 0);
    printf("  commanded a LEFT turn; gyro integrated %+.0f deg\n", (double)yaw);
    if (yaw > 30.0f)
        result("left turn reads positive yaw", 1, NULL);
    else if (yaw < -30.0f)
        result("left turn reads positive yaw", 0,
               "if test 6 passed: flip GYRO_SIGN in hal_board.c; else fix motors first");
    else
        result("car turned", 0, "barely moved: low battery, brown-out, or wheels slipping");
}

/* ---- measurements for the simulation ----------------------------------- */

static float s_vmax = NAN, s_tau = NAN, s_brake = NAN;

/* Drive at the wall with heading hold, brake at 0.65 m: fit top speed,
 * motor lag and braking deceleration. */
static void m_speed_brake(void)
{
    printf("\n== 8. MEASURE top speed, motor lag, braking ==\n");
    wait_enter("car on the floor, facing a flat wall 1.8..3 m ahead, path clear");
    const float duty = 0.8f;

    car_config_t cfg;
    car_config_default(&cfg);
    estimator_t est;
    heading_ctl_t ctl;
    est_init(&est);
    ctl_init(&ctl);
    hal_pan_set_deg(0);
    float bias, sd;
    gyro_stats(1000, &bias, &sd);
    est.bias = DEG2RAD(bias);

    float d0s[5];
    for (int i = 0; i < 5; i++)
        d0s[i] = range_once();
    qsort(d0s, 5, sizeof d0s[0], cmp_float);
    const float d0 = d0s[2];
    if (isnan(d0) || d0 < 1.2f) {
        result("start 1.2 m or more from the wall", 0, "move the car back and repeat");
        return;
    }

    static float ts[MAX_SAMPLES], ds[MAX_SAMPLES];
    int n = 0;
    pinger_t *p = &s_ping;
    const float t0 = now_s();
    float t_brake = NAN;
    bool aborted = false;
    s_bumped = false;

    while (now_s() - t0 < 8.0f) {
        const float t = now_s() - t0;
        const bool braking = !isnan(t_brake);
        est_gyro_update(&est, DEG2RAD(hal_gyro_yaw_dps()), 0.01f);
        motor_cmd_t out = { 0, 0 };
        if (!braking)
            out = ctl_step(&ctl, &cfg, duty * cfg.v_max, 0.0f, est.yaw, est.yaw_rate, true, 0.01f);
        hal_motor_set(out.left, out.right);

        float d;
        if (ping_step(p, &d) && !isnan(d) && n < MAX_SAMPLES) {
            ts[n] = (float)((double)p->t_trig * 1e-6) - t0;
            ds[n] = d;
            n++;
            if (!braking && d <= 0.65f)
                t_brake = t;
        }
        if (!braking && (s_bumped || hal_bumper_read() || t > 5.0f)) {
            aborted = true;
            t_brake = t;
        }
        if (braking && t - t_brake > 1.5f)
            break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    hal_motor_set(0, 0);
    if (aborted || isnan(t_brake)) {
        result("run completed", 0, "bumper, timeout or no wall seen: check aim and space");
        return;
    }

    /* steady speed: readings in the 0.6 s before braking */
    float xs[MAX_SAMPLES], ys[MAX_SAMPLES];
    int m = 0;
    for (int i = 0; i < n; i++)
        if (ts[i] > t_brake - 0.6f && ts[i] <= t_brake) { xs[m] = ts[i]; ys[m] = ds[i]; m++; }
    if (m < 5) {
        result("enough readings at speed", 0, "echo dropped out: aim square-on at the wall");
        return;
    }
    float a, b;
    fit_line(xs, ys, m, &a, &b);
    const float v = -b;
    /* first-order lag delays the distance line by tau: it crosses d0 at t = tau */
    const float tau = (a - d0) / v;
    float fin[MAX_SAMPLES];
    int k = 0;
    for (int i = 0; i < n; i++)
        if (ts[i] > t_brake + 1.0f) fin[k++] = ds[i];
    qsort(fin, k, sizeof fin[0], cmp_float);
    const float d_stop = k ? (a + b * t_brake) - fin[k / 2] : NAN;

    /* invert the braking model of safety.c for the deceleration */
    float dec = NAN;
    if (!isnan(d_stop) && tau > 0.0f) {
        if (d_stop <= v * tau) {
            dec = v / tau;                      /* lag-limited: at least this */
        } else {
            float lo = 0.1f, hi = v / tau;
            for (int i = 0; i < 30; i++) {
                const float mid = 0.5f * (lo + hi), vt = mid * tau;
                const float dist = (v * v - vt * vt) / (2 * mid) + vt * tau;
                if (dist > d_stop) lo = mid; else hi = mid;
            }
            dec = 0.5f * (lo + hi);
        }
    }
    s_vmax = v / duty; s_tau = tau; s_brake = dec;
    printf("  start %.2f m; %d readings; speed at duty %.1f: %.3f m/s\n",
           (double)d0, n, (double)duty, (double)v);
    printf("  stopping distance after the brake command: %.3f m\n", (double)d_stop);
    printf("  => v_max %.3f m/s  tau %.3f s  braking %.2f m/s^2\n",
           (double)s_vmax, (double)s_tau, (double)s_brake);
    result("speed measured", v > 0.05f && v < 1.5f, "implausible: check the ultrasonic");
}

/* Spin in place and drive open-loop straight: effective track width and
 * left/right mismatch from the gyro. */
static void m_track_mismatch(void)
{
    printf("\n== 9. MEASURE track width and motor mismatch ==\n");
    wait_enter("car on the floor, 1 m clear ahead and 30 cm all around");
    const float vmax = isnan(s_vmax) ? 0.7f : s_vmax;
    float bias, sd;
    gyro_stats(1000, &bias, &sd);

    /* spin left then right at duty 0.5, average the steady rates */
    float wsum = 0;
    int wn = 0;
    for (int dir = 1; dir >= -1; dir -= 2) {
        for (int t = 0; t < 1200; t += 10) {
            hal_motor_set(-0.5f * dir, 0.5f * dir);
            const float w = hal_gyro_yaw_dps() - bias;
            if (t >= 600) { wsum += dir * w; wn++; }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        hal_motor_set(0, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    const float w_spin = DEG2RAD(wsum / wn);
    const float track = vmax / w_spin;             /* omega = v_max / B at +/-0.5 */

    /* open-loop straight at duty 0.5: residual turn rate = mismatch */
    float ssum = 0;
    int sn = 0;
    for (int t = 0; t < 1500; t += 10) {
        hal_motor_set(0.5f, 0.5f);
        if (t >= 700) { ssum += hal_gyro_yaw_dps() - bias; sn++; }
        if (hal_bumper_read())
            break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    hal_motor_set(0, 0);
    const float w_str = DEG2RAD(ssum / (sn ? sn : 1));
    const float mismatch = -w_str * track / (0.5f * vmax);   /* + = right weaker */
    printf("  spin rate %.0f deg/s -> effective track %.3f m\n",
           (double)RAD2DEG(w_spin), (double)track);
    printf("  straight at duty 0.5 turns %+.1f deg/s -> mismatch %+.3f (%+.0f %%)\n",
           (double)RAD2DEG(w_str), (double)mismatch, (double)(mismatch * 100));
    printf("\n  SIM PARAMS: v_max=%.3f tau=%.3f brake_decel=%.2f track_eff=%.3f mismatch=%+.3f\n",
           (double)s_vmax, (double)s_tau, (double)s_brake, (double)track, (double)mismatch);
    printf("  (copy these into sim_params_default() / car_config_default())\n");
    result("track width plausible (0.1..0.4 m)", track > 0.1f && track < 0.4f,
           "spin rate odd: gyro saturating or wheels slipping");
}

/* ====================================================================== */
/* Menu                                                                   */
/* ====================================================================== */

static void run(char c)
{
    switch (c) {
    case '1': t_info(); break;
    case '2': t_gyro(); break;
    case '3': t_ultrasonic(); break;
    case '4': t_servo(); break;
    case '5': t_bumpers(); break;
    case '6': t_motors_air(); break;
    case '7': t_spin_floor(); break;
    case '8': m_speed_brake(); break;
    case '9': m_track_mismatch(); break;
    case 'a': for (const char *s = "1234567"; *s; s++) run(*s); break;
    default: break;
    }
}

static void summary(void)
{
    printf("\n== %d PASS, %d FAIL, %d CHECK ==\n", s_pass, s_fail, s_check);
}

void selftest_run(void)
{
    s_echo_sem = xSemaphoreCreateBinary();
    hal_ultrasonic_init(echo_isr, NULL);
    hal_bumper_init(bumper_isr, NULL);
    hal_motor_set(0, 0);
    hal_pan_set_deg(0);

    if (AUTO) {
        /* facing the wall in the sim: measurements first, then the rest */
        printf("SELFTEST (simulated car, unattended)\n");
        for (const char *s = "981234567"; *s; s++)
            run(*s);
        summary();
        printf("SELFTEST DONE\n");
        for (;;)
            vTaskDelay(portMAX_DELAY);
    }

    for (;;) {
        printf("\n=== robot car self-test ===\n"
               " 1 power and parts      2 gyro at rest      3 ultrasonic\n"
               " 4 pan servo            5 bumpers           6 motors (wheels in the air)\n"
               " 7 spin on floor (motor + gyro direction)\n"
               " 8 MEASURE speed/lag/braking (facing a wall)\n"
               " 9 MEASURE track width/mismatch\n"
               " a run 1-7              s summary\n> ");
        fflush(stdout);
        char b[8];
        read_line(b, sizeof b);
        if (b[0] == 's')
            summary();
        else
            run(b[0]);
    }
}
