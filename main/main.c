/*
 * Embedded Systems Project - ELEGOO Smart Robot Car V4.0 firmware.
 *
 * The tasks here are deliberately thin: all decisions are made by the
 * plain-C logic in components/car_core (car_app.c, ranger.c), which the
 * native simulation harness in sim/ also runs unchanged. This file only
 * moves data between interrupts, queues, that logic and the HAL.
 *
 * Tasks (priority high -> low):
 *   control    20  100 Hz, woken by the control-timer ISR or the bumper ISR;
 *                  heading-hold + safety + navigator, drives the motors
 *   ranging    18  every 60 ms: trigger the HC-SR04, wait for the echo ISR,
 *                  queue the reading, step the pan servo
 *   host       10  parses console commands (later: the laptop link)
 *   telemetry   5  prints status and timing evidence (data out)
 *   (CAR_SIM adds the simulated world's task inside hal_sim.c, and a
 *    sim-link task at the host's priority that feeds the scenario's
 *    commands into command_q, where laptop commands will arrive later.)
 *
 * Interrupts (all short, IRAM, FromISR APIs only):
 *   control tick   timer alarm      -> task notify bit to control
 *   echo edge      GPIO any-edge    -> pulse width by notify to ranging
 *   bumper         GPIO falling     -> task notify bit to control (instant stop)
 *
 * Queues:
 *   command_q    host -> control          nav_cmd_t       (commands in)
 *   range_q      ranging -> control       range_reading_t
 *   telemetry_q  control -> telemetry     telemetry_t     (status out)
 */
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "car_app.h"
#include "car_config.h"
#include "hal.h"
#include "ranger.h"
#ifdef CAR_SELFTEST
#include "selftest.h"
#endif

#ifdef CAR_SIM
#include "sim_scenario.h"
#endif

static const char *TAG = "car";

/* ---- priorities (higher = more urgent) ----------------------------------- */
#define PRIO_CONTROL   20   /* hard real-time: never starved by anything below */
#define PRIO_RANGING   18   /* obstacle data feeds the emergency brake         */
#define PRIO_HOST      10   /* command parsing; tolerates delay                */
#define PRIO_TELEM      5   /* printing; may lag or drop samples               */

#define SCOPE_GPIO     23   /* Firebeetle "MOSI" pin: high during control (scope) */

/* control-task notification bits */
#define NOTIFY_TICK  (1u << 0)
#define NOTIFY_BUMP  (1u << 1)

/* Control status + timing evidence sent to the telemetry task. */
typedef struct {
    car_status_t st;
    uint32_t exec_max_us;     /* longest control step since the last sample */
    uint32_t period_max_us;   /* longest gap between control steps          */
    uint32_t ticks;
} telemetry_t;

static car_config_t  s_cfg;          /* read-only once the tasks start */
static car_app_t     s_app;          /* owned by the control task      */
static TaskHandle_t  s_control_task;
static TaskHandle_t  s_ranging_task;
static QueueHandle_t s_command_q;
static QueueHandle_t s_range_q;
static QueueHandle_t s_telemetry_q;
static int64_t       s_echo_rise_us; /* written only by the echo ISR */

/* ====================================================================== */
/* Interrupt service routines                                             */
/* ====================================================================== */

/* Echo pin edge: remember the rising edge, report the width on the
 * falling edge. Distance maths happens later in the ranging task. */
static void IRAM_ATTR on_echo_edge(int level, int64_t t_us, void *arg)
{
    if (level) {
        s_echo_rise_us = t_us;
        return;
    }
    const uint32_t width = (uint32_t)(t_us - s_echo_rise_us);
    BaseType_t hp = pdFALSE;
    xTaskNotifyFromISR(s_ranging_task, width, eSetValueWithOverwrite, &hp);
    portYIELD_FROM_ISR(hp);
}

/* Bumper switch closed: wake the control task now rather than at the next
 * tick; it reads the switches and brakes. */
static void IRAM_ATTR on_bumper(void *arg)
{
    BaseType_t hp = pdFALSE;
    xTaskNotifyFromISR(s_control_task, NOTIFY_BUMP, eSetBits, &hp);
    portYIELD_FROM_ISR(hp);
}

#ifdef CAR_SIM
/* Under QEMU a gptimer ISR that runs late misses its auto-reloaded alarm
 * and never fires again, so the sim build ticks from an esp_timer whose
 * callback is dispatched from the timer interrupt (still a real ISR). */
static void IRAM_ATTR on_control_tick(void *arg)
{
    BaseType_t hp = pdFALSE;
    xTaskNotifyFromISR(s_control_task, NOTIFY_TICK, eSetBits, &hp);
    portYIELD_FROM_ISR(hp);
}
#else
static bool IRAM_ATTR on_control_tick(gptimer_handle_t timer,
                                      const gptimer_alarm_event_data_t *edata,
                                      void *arg)
{
    BaseType_t hp = pdFALSE;
    xTaskNotifyFromISR(s_control_task, NOTIFY_TICK, eSetBits, &hp);
    return hp == pdTRUE;
}
#endif

/* ====================================================================== */
/* Control task                                                           */
/* ====================================================================== */

static void control_task(void *arg)
{
    const int telem_every = (int)(0.2f / s_cfg.control_period_s);   /* 5 Hz */
    int      telem_div = 0;
    uint32_t exec_max = 0, period_max = 0, ticks = 0;
    int64_t  last_start = 0;

    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, UINT32_MAX, &bits, portMAX_DELAY);

        gpio_set_level(SCOPE_GPIO, 1);             /* timing evidence: HIGH */
        const int64_t now = esp_timer_get_time();
        if (last_start && now - last_start > period_max)
            period_max = (uint32_t)(now - last_start);
        last_start = now;

        range_reading_t r;
        while (xQueueReceive(s_range_q, &r, 0) == pdTRUE)
            app_on_range(&s_app, &r, now);
        nav_cmd_t c;
        while (xQueueReceive(s_command_q, &c, 0) == pdTRUE)
            app_on_command(&s_app, &c, now);

        const motor_cmd_t out = app_control_step(&s_app, now, hal_gyro_yaw_dps(),
                                                 hal_bumper_read());
        hal_motor_set(out.left, out.right);
#ifdef CAR_SIM
        hal_sim_observe(app_status(&s_app));      /* test probe, sim only */
#endif

        const uint32_t exec = (uint32_t)(esp_timer_get_time() - now);
        gpio_set_level(SCOPE_GPIO, 0);             /* timing evidence: LOW */
        if (exec > exec_max)
            exec_max = exec;
        ticks++;

        /* hand a sample to telemetry; never block the control loop */
        if (++telem_div >= telem_every || (bits & NOTIFY_BUMP)) {
            telem_div = 0;
            const telemetry_t t = {
                .st = *app_status(&s_app), .exec_max_us = exec_max,
                .period_max_us = period_max, .ticks = ticks,
            };
            if (xQueueSend(s_telemetry_q, &t, 0) == pdTRUE)
                exec_max = period_max = 0;
        }
    }
}

/* ====================================================================== */
/* Ranging task                                                           */
/* ====================================================================== */

static void ranging_task(void *arg)
{
    ranger_t rg;
    ranger_init(&rg, &s_cfg);
    hal_pan_set_deg(ranger_target_deg(&rg));

    const TickType_t period = pdMS_TO_TICKS((uint32_t)(s_cfg.ranging_period_s * 1000.0f));
    const TickType_t wait   = pdMS_TO_TICKS((uint32_t)(s_cfg.echo_timeout_s * 1000.0f));
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last, period);

        ulTaskNotifyValueClear(NULL, UINT32_MAX);   /* drop any late echo */
        xTaskNotifyStateClear(NULL);
        const int64_t t_trig = esp_timer_get_time();
        hal_ultrasonic_trigger();

        uint32_t width = 0;
        if (xTaskNotifyWait(0, UINT32_MAX, &width, wait) != pdTRUE)
            width = 0;                              /* no echo: timeout */

        const range_reading_t r = ranger_reading(&rg, t_trig, width);
        xQueueSend(s_range_q, &r, 0);               /* drop if full */

        /* move the servo now: it has the rest of the period to slew */
        ranger_advance(&rg, esp_timer_get_time());
        hal_pan_set_deg(ranger_target_deg(&rg));
    }
}

/* ====================================================================== */
/* Host task - console commands in                                        */
/* ====================================================================== */

static void host_task(void *arg)
{
    char     line[96];
    uint32_t seq = 0;
    for (;;) {
        if (fgets(line, sizeof line, stdin) == NULL) {
            clearerr(stdin);                        /* no input yet */
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        nav_cmd_t cmd = { .seq = ++seq, .t_sent_us = esp_timer_get_time() };
        float a = 0, b = 0;
        char  m[8] = "rel";
        if (strncmp(line, "stop", 4) == 0) {
            cmd.type = NAV_CMD_STOP;
        } else if (sscanf(line, "square %f %f", &a, &b) >= 1) {
            cmd.type = NAV_CMD_MISSION_SQUARE; cmd.value = a; cmd.speed = b > 0 ? b : 0.3f;
        } else if (sscanf(line, "straight %f %f", &a, &b) == 2) {
            cmd.type = NAV_CMD_DRIVE_STRAIGHT; cmd.value = a; cmd.speed = b;
        } else if (sscanf(line, "go %f", &a) == 1) {
            cmd.type = NAV_CMD_DRIVE_UNTIL_BLOCKED; cmd.speed = a;
        } else if (sscanf(line, "drive %f %f %7s", &a, &b, m) >= 2) {
            cmd.type    = NAV_CMD_DRIVE;
            cmd.speed   = a;
            cmd.heading = DEG2RAD(b);
            cmd.mode    = strncmp(m, "abs", 3) == 0 ? HEADING_ABS : HEADING_REL;
        } else {
            printf("commands: stop | square <side_m> [speed] | straight <m> <speed>\n"
                   "          go <speed> | drive <speed> <heading_deg> [rel|abs]\n");
            continue;
        }
        xQueueSend(s_command_q, &cmd, portMAX_DELAY);
    }
}

/* ====================================================================== */
/* Telemetry task - status out                                            */
/* ====================================================================== */

static const char *reason_name(safety_reason_t r)
{
    static const char *n[] = { "ok", "governed", "EBRAKE", "stale", "BUMPER", "calib" };
    return (unsigned)r < sizeof n / sizeof n[0] ? n[r] : "?";
}

static void telemetry_task(void *arg)
{
    telemetry_t t;
    for (;;) {
        if (xQueueReceive(s_telemetry_q, &t, portMAX_DELAY) != pdTRUE)
            continue;
        const car_status_t *s = &t.st;
        printf("T t=%.2f mode=%d leg=%d v=%.2f/%.2f est=%.2f yaw=%.1f sp=%.1f "
               "free=%.2f stop=%.2f %s duty=%+.2f/%+.2f ebrk=%lu lat=%.1fms "
               "exec=%luus per=%luus\n",
               (double)(s->t_us * 1e-6), s->nav_mode, s->leg,
               (double)s->v_request, (double)s->v_allowed, (double)s->v_est,
               (double)RAD2DEG(s->yaw), (double)RAD2DEG(s->yaw_sp),
               (double)s->free_m, (double)s->stop_m, reason_name(s->reason),
               (double)s->out.left, (double)s->out.right,
               (unsigned long)s->ebrakes, (double)(s->max_brake_latency_us / 1000.0f),
               (unsigned long)t.exec_max_us, (unsigned long)t.period_max_us);

#ifdef CAR_SIM
        /* verdict for scripted QEMU runs (ground truth from the simulator) */
        char verdict[256];
        if (hal_sim_verdict(verdict, sizeof verdict)) {
            hal_sim_report("finished", NULL);
            printf("QEMU RESULT: %s\n", verdict);
        }
#endif
    }
}

/* ====================================================================== */
/* Set-up                                                                 */
/* ====================================================================== */

static void start_control_timer(void)
{
    const uint64_t period_us = (uint64_t)(s_cfg.control_period_s * 1e6f);
#ifdef CAR_SIM
    const esp_timer_create_args_t args = {
        .callback = on_control_tick, .name = "control",
        .dispatch_method = ESP_TIMER_ISR,
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, period_us));
#else
    gptimer_handle_t timer;
    const gptimer_config_t cfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,                  /* 1 us ticks */
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &timer));
    const gptimer_event_callbacks_t cbs = { .on_alarm = on_control_tick };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, NULL));
    const gptimer_alarm_config_t alarm = {
        .reload_count = 0, .alarm_count = period_us,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));
#endif
}

#ifdef CAR_SIM
#ifndef CAR_SIM_SCENARIO
#define CAR_SIM_SCENARIO "square"
#endif

/* Scenario: the build-time default, unless a "scenario <spec>" line
 * arrives on the console within 1.5 s of the "SIM?" prompt
 * (sim/run_qemu.py answers the prompt). */
static void sim_pick_scenario(scn_params_t *p)
{
    if (!scn_parse(CAR_SIM_SCENARIO, p))
        scn_parse("square", p);
    char line[160];
    printf("SIM? scenario (default: %s)\n", CAR_SIM_SCENARIO);   /* prompt */
    fflush(stdout);
    const int64_t until = esp_timer_get_time() + 1500000;
    while (esp_timer_get_time() < until) {
        if (fgets(line, sizeof line, stdin) == NULL) {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (strncmp(line, "scenario ", 9) == 0) {
            if (scn_parse(line + 9, p))
                break;
            ESP_LOGW(TAG, "bad scenario spec: %s", line + 9);
        }
    }
    char spec[128];
    scn_spec(p, spec, sizeof spec);
    ESP_LOGI(TAG, "sim scenario: %s", spec);
}

/* Stand-in for the laptop link: forwards the scenario's commands into the
 * same queue host commands use. */
static void sim_link_task(void *arg)
{
    for (;;) {
        nav_cmd_t c;
        while (hal_sim_next_command(&c))
            xQueueSend(s_command_q, &c, 0);
        vTaskDelay(1);
    }
}
#endif

void app_main(void)
{
    car_config_default(&s_cfg);
#ifdef CAR_SELFTEST
    /* bench self-test build: no control tasks, just the test menu */
#ifdef CAR_SIM
    scn_params_t bench;            /* simulated car facing a wall 2.5 m away */
    scn_parse("estop", &bench);
    hal_sim_setup(&bench, &s_cfg);
#endif
    hal_init();
    selftest_run();
#endif
#ifdef CAR_SIM
    scn_params_t scn;
    sim_pick_scenario(&scn);
    hal_sim_setup(&scn, &s_cfg);        /* may adjust the firmware config */
#endif
    app_init(&s_app, &s_cfg);
    ESP_LOGI(TAG, "robot car starting: control %.0f Hz, ranging every %.0f ms",
             (double)(1.0f / s_cfg.control_period_s),
             (double)(s_cfg.ranging_period_s * 1000.0f));

    s_command_q   = xQueueCreate(16, sizeof(nav_cmd_t));
    s_range_q     = xQueueCreate(4, sizeof(range_reading_t));
    s_telemetry_q = xQueueCreate(8, sizeof(telemetry_t));

    const gpio_config_t scope = {
        .pin_bit_mask = 1ULL << SCOPE_GPIO, .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&scope));

    hal_init();

    xTaskCreate(control_task,   "control",   4096, NULL, PRIO_CONTROL, &s_control_task);
    xTaskCreate(ranging_task,   "ranging",   3072, NULL, PRIO_RANGING, &s_ranging_task);
    xTaskCreate(host_task,      "host",      4096, NULL, PRIO_HOST,    NULL);
    xTaskCreate(telemetry_task, "telemetry", 4096, NULL, PRIO_TELEM,   NULL);

    /* ISRs only after the tasks they notify exist */
    hal_ultrasonic_init(on_echo_edge, NULL);
    hal_bumper_init(on_bumper, NULL);
    start_control_timer();

#ifdef CAR_SIM
    xTaskCreate(sim_link_task, "sim_link", 3072, NULL, PRIO_HOST, NULL);
#endif
}
