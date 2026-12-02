/*
 * Simulated-car HAL (compiled when CAR_SIM is defined).
 *
 * The car, its sensors and the room are the plain-C model in
 * components/car_sim (the same code the native harness uses). This file
 * only couples that model to the firmware's clock and interrupt system:
 *
 *  - Physics time follows esp_timer: every HAL call first steps the world
 *    in 1 ms increments up to "now", and a high-priority world task does
 *    the same every 5 ms so the world keeps moving between calls.
 *  - hal_ultrasonic_trigger() fires the modelled HC-SR04 and schedules the
 *    echo pulse's rising and falling edges on one-shot esp_timers with
 *    ESP_TIMER_ISR dispatch, so the firmware's echo handler really runs
 *    in interrupt context and measures the pulse width itself.
 *  - A bumper switch closing triggers the firmware's bumper handler the
 *    same way.
 *
 * QEMU does not run in real time, so absolute timing here is only
 * approximate; the QEMU build checks behaviour, the native harness checks
 * numbers.
 */
#include "hal.h"

#include <math.h>
#include <stdio.h>

#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "sim_world.h"

#define WORLD_PERIOD_US  5000
#define STEP_US          1000
#define MAX_CATCHUP_US   200000   /* after a long stall, skip ahead      */
#define PRIO_WORLD       (configMAX_PRIORITIES - 2)

static const char *TAG = "hal_sim";

static sim_world_t       s_w;
static SemaphoreHandle_t s_lock;
static int64_t           s_epoch_us;       /* esp_timer time of world t=0 */
static TaskHandle_t      s_world_task;

static void (*s_build)(sim_world_t *, void *);
static void  *s_build_ctx;

static hal_echo_isr_t    s_echo_isr;
static void             *s_echo_arg;
static hal_bumper_isr_t  s_bump_isr;
static void             *s_bump_arg;
static esp_timer_handle_t s_rise_timer, s_fall_timer, s_bump_timer, s_world_timer;
static uint8_t           s_prev_bumper;

/* ---- world clock ------------------------------------------------------- */

/* Step the physics up to the current esp_timer time. Caller holds s_lock. */
static void advance_locked(void)
{
    int64_t target = esp_timer_get_time() - s_epoch_us;
    if (target - s_w.t_us > MAX_CATCHUP_US) {
        /* the emulator stalled: drop the backlog rather than lag forever */
        s_epoch_us += target - s_w.t_us - MAX_CATCHUP_US;
        target = s_w.t_us + MAX_CATCHUP_US;
    }
    /* fixed target: if stepping is slower than real time we must not
     * chase a moving clock */
    while (s_w.t_us + STEP_US <= target) {
        sim_step(&s_w, STEP_US * 1e-6f);
        const uint8_t b = sim_bumper(&s_w);
        if ((b & ~s_prev_bumper) && s_bump_isr)
            esp_timer_start_once(s_bump_timer, 1);     /* switch just closed */
        s_prev_bumper = b;
    }
}

static void lock(void)   { xSemaphoreTake(s_lock, portMAX_DELAY); advance_locked(); }
static void unlock(void) { xSemaphoreGive(s_lock); }

/* esp_timer (task dispatch) -> wake the world task */
static void world_tick_cb(void *arg)
{
    xTaskNotifyGive(s_world_task);
}

static void world_task(void *arg)
{
    int64_t next_print = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        lock();
        const bool print = s_w.t_us >= next_print;
        unlock();
        if (print) {
            next_print += 2000000;
            hal_sim_report("tick", NULL);
        }
    }
}

/* ---- ISR-context edges ----------------------------------------------------- */

static void IRAM_ATTR echo_rise_cb(void *arg)
{
    if (s_echo_isr)
        s_echo_isr(1, esp_timer_get_time(), s_echo_arg);
}

static void IRAM_ATTR echo_fall_cb(void *arg)
{
    if (s_echo_isr)
        s_echo_isr(0, esp_timer_get_time(), s_echo_arg);
}

static void IRAM_ATTR bump_cb(void *arg)
{
    if (s_bump_isr)
        s_bump_isr(s_bump_arg);
}

static esp_timer_handle_t make_timer(esp_timer_cb_t cb, const char *name,
                                     esp_timer_dispatch_t how)
{
    const esp_timer_create_args_t args = {
        .callback = cb, .name = name, .dispatch_method = how,
    };
    esp_timer_handle_t t;
    ESP_ERROR_CHECK(esp_timer_create(&args, &t));
    return t;
}

/* ---- HAL ----------------------------------------------------------------- */

void hal_sim_setup(void (*build)(sim_world_t *w, void *ctx), void *ctx)
{
    s_build     = build;
    s_build_ctx = ctx;
}

void hal_init(void)
{
    sim_params_t p;
    sim_params_default(&p);
    sim_init(&s_w, &p);
    if (s_build)
        s_build(&s_w, s_build_ctx);

    s_lock = xSemaphoreCreateMutex();
    s_rise_timer = make_timer(echo_rise_cb, "echo_rise", ESP_TIMER_ISR);
    s_fall_timer = make_timer(echo_fall_cb, "echo_fall", ESP_TIMER_ISR);
    s_bump_timer = make_timer(bump_cb, "bumper", ESP_TIMER_ISR);
    s_world_timer = make_timer(world_tick_cb, "world", ESP_TIMER_TASK);

    xTaskCreate(world_task, "world", 4096, NULL, PRIO_WORLD, &s_world_task);
    s_epoch_us = esp_timer_get_time();
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_world_timer, WORLD_PERIOD_US));

    ESP_LOGI(TAG, "simulated car ready: %d obstacles, pose (%.2f, %.2f, %.0f deg)",
             s_w.n_ob, (double)s_w.x, (double)s_w.y, (double)(s_w.yaw * 57.29578f));
}

void hal_motor_set(float left, float right)
{
    lock();
    sim_set_motors(&s_w, left, right);
    unlock();
}

void hal_ultrasonic_init(hal_echo_isr_t isr, void *arg)
{
    s_echo_isr = isr;
    s_echo_arg = arg;
}

void hal_ultrasonic_trigger(void)
{
    lock();
    const uint32_t width = sim_ultrasonic(&s_w, NULL);
    const int64_t  lat   = (int64_t)(s_w.p.us_latency_s * 1e6f);
    unlock();
    if (width == 0)
        return;                        /* module busy: trigger ignored */
    esp_timer_stop(s_rise_timer);
    esp_timer_stop(s_fall_timer);
    esp_timer_start_once(s_rise_timer, lat);
    esp_timer_start_once(s_fall_timer, lat + width);
}

float hal_gyro_yaw_dps(void)
{
    lock();
    const float r = sim_gyro_dps(&s_w);
    unlock();
    return r;
}

void hal_pan_set_deg(float deg)
{
    lock();
    sim_set_pan(&s_w, deg);
    unlock();
}

void hal_bumper_init(hal_bumper_isr_t isr, void *arg)
{
    s_bump_isr = isr;
    s_bump_arg = arg;
}

uint8_t hal_bumper_read(void)
{
    lock();
    const uint8_t b = sim_bumper(&s_w);
    unlock();
    return b;
}

int hal_sim_report(const char *event, float *front_gap)
{
    lock();
    const float t = (float)s_w.t_us * 1e-6f;
    const float x = s_w.x, y = s_w.y, yaw = s_w.yaw * 57.29578f;
    const float gap = sim_front_gap(&s_w), clr = sim_clearance(&s_w);
    const unsigned coll = s_w.collisions;
    unlock();
    printf("SIM[%s] t=%.2f pose=(%.3f,%.3f,%.1f) front_gap=%.3f clearance=%.3f collisions=%u\n",
           event, (double)t, (double)x, (double)y, (double)yaw,
           (double)gap, (double)clr, coll);
    if (front_gap)
        *front_gap = gap;
    return (int)coll;
}
