/*
 * Embedded Systems Project - ELEGOO Smart Robot Car V4.0 firmware.
 *
 * The tasks here are deliberately thin: all decisions are made by the
 * plain-C logic in components/car_core (car_app.c, ranger.c), which has
 * no ESP-IDF dependencies. This file only moves data between interrupts,
 * queues, that logic and the HAL.
 *
 * Tasks (priority high -> low; CORE_0 = realtime, CORE_1 = everything else):
 *   control    20  CORE_0  100 Hz, woken by the control-timer ISR or the
 *                  bumper ISR; heading-hold + safety + navigator, drives motors
 *   ranging    18  CORE_0  every 60 ms: trigger the HC-SR04, wait for the echo
 *                  ISR, queue the reading, step the pan servo
 *   rc         10  CORE_1  WiFi/UDP remote link: decodes datagrams from the
 *                  laptop into commands (see rc_link.c)
 *   host       10  CORE_1  parses console commands
 *   telemetry   5  CORE_1  prints status and timing evidence (data out)
 *
 * Both the console (host) and the remote link (rc) produce the same
 * nav_cmd_t onto command_q; the control task cannot tell them apart.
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
#include "freertos/FreeRTOS.h"  // IWYU pragma: keep  (must precede task.h/queue.h)
#include "freertos/queue.h"
#include "freertos/task.h"

#include "car_app.h"
#include "car_config.h"
#include "hal.h"
#include "ranger.h"
#include "rc_link.h"


static const char *TAG = "car";

/* ---- priorities (higher = more urgent) ----------------------------------- */
#define PRIO_CONTROL   20   /* hard real-time: never starved by anything below */
#define PRIO_RANGING   18   /* obstacle data feeds the emergency brake         */
#define PRIO_HOST      10   /* command parsing; tolerates delay                */
#define PRIO_RC        10   /* remote-control link; tolerates delay            */
#define PRIO_TELEM      5   /* printing; may lag or drop samples               */

/* ---- core affinity -------------------------------------------------------
 * CORE_0 (PRO_CPU) is reserved for the realtime loop: the control and
 * ranging tasks, plus the control-tick/echo/bumper ISRs (registered from
 * app_main, which runs on CORE_0). Everything that can block or burst -- the
 * WiFi/UDP remote link, console parsing, telemetry printing -- runs on
 * CORE_1 (APP_CPU). The WiFi/lwIP stack is moved to CORE_1 in
 * sdkconfig.defaults so it does not disturb CORE_0. */
#define CORE_RT     0   /* PRO_CPU: realtime                                   */
#define CORE_AUX    1   /* APP_CPU: link + console + telemetry                 */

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

static bool IRAM_ATTR on_control_tick(gptimer_handle_t timer,
                                      const gptimer_alarm_event_data_t *edata,
                                      void *arg)
{
    BaseType_t hp = pdFALSE;
    xTaskNotifyFromISR(s_control_task, NOTIFY_TICK, eSetBits, &hp);
    return hp == pdTRUE;
}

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
        uint32_t bits = 0; // notification value

        xTaskNotifyWait(0, UINT32_MAX, &bits, portMAX_DELAY); // block until control_task receives a task notification

        gpio_set_level(SCOPE_GPIO, 1);             /* timing evidence: HIGH */
        const int64_t now = esp_timer_get_time();
        if (last_start && now - last_start > period_max)
            period_max = (uint32_t)(now - last_start);
        last_start = now;

        // range queue consumer
        range_reading_t r;
        while (xQueueReceive(s_range_q, &r, 0) == pdTRUE)
            app_on_range(&s_app, &r, now);

        // command queue consumer
        nav_cmd_t c;
        while (xQueueReceive(s_command_q, &c, 0) == pdTRUE)
            app_on_command(&s_app, &c, now);

        const motor_cmd_t out = app_control_step(&s_app, now, hal_gyro_yaw_dps(),
                                                 hal_bumper_read());
        hal_motor_set(out.left, out.right);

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

/* Read one command line from the console. The UART console never blocks
 * and `idf.py monitor` sends each key as it is typed, so fgets() would
 * return half-typed pieces: collect characters until Enter instead, and
 * echo them so the user sees what they type. */
static void read_line(char *buf, size_t n)
{
    size_t len = 0;
    for (;;) {
        const int c = getchar();
        if (c == EOF) {
            clearerr(stdin);                        /* no input yet */
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (len == 0)
                continue;                           /* skip blank lines / CRLF */
            break;
        }
        if (c == '\b' || c == 0x7f) {               /* backspace */
            if (len > 0) {
                len--;
                fputs("\b \b", stdout);
            }
        } else if (len < n - 1) {
            buf[len++] = (char)c;
            putchar(c);
        }
        fflush(stdout);
    }
    buf[len] = '\0';
    putchar('\n');
}

static void host_task(void *arg)
{
    char     line[96];
    uint32_t seq = 0;
    for (;;) {
        read_line(line, sizeof line);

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

/* Per-task CPU time since boot, as a text table. The percentages are of one
 * core's time: this is a dual-core chip, so all tasks together (IDLE0 and
 * IDLE1 included) add up to about 200%. */
static void print_cpu_load(void)
{
    static char buf[1024];   /* static: too big for the task's stack */
    static const char head[] = "CPU task  run-time(us)  %one-core (since boot)\n";

    memcpy(buf, head, sizeof head - 1);
    /* No length argument: ~40 bytes a task, about 15 tasks, fits. */
    vTaskGetRunTimeStats(buf + sizeof head - 1);
    fputs(buf, stdout);
    rc_link_send(buf, strlen(buf));
}

static void telemetry_task(void *arg)
{
    telemetry_t t;
    char        line[256];
    int         samples = 0;
    for (;;) {
        if (xQueueReceive(s_telemetry_q, &t, portMAX_DELAY) != pdTRUE)
            continue;
        const car_status_t *s = &t.st;
        int n = snprintf(line, sizeof line,
               "T t=%.2f mode=%d leg=%d v=%.2f/%.2f est=%.2f yaw=%.1f sp=%.1f "
               "free=%.2f stop=%.2f %s duty=%+.2f/%+.2f ebrk=%lu lat=%.1fms "
               "exec=%luus per=%luus\n",
               (double)(s->t_us * 1e-6), s->nav_mode, s->leg,
               (double)s->v_request, (double)s->v_allowed, (double)s->v_est,
               (double)RAD2DEG(s->yaw), (double)RAD2DEG(s->yaw_sp),
               (double)s->free_m, (double)s->stop_m, reason_name(s->reason),
               (double)s->out.left, (double)s->out.right,
               (unsigned long)s->ebrakes, (double)(s->max_brake_latency_us / 1000.0f),
               (unsigned long)t.exec_max_us, (unsigned long)t.period_max_us);
        if (n >= (int)sizeof line)                 /* snprintf returns the untruncated length */
            n = sizeof line - 1;
        fputs(line, stdout);                       /* USB */
        if (n > 0)
            rc_link_send(line, (size_t)n);         /* Wi-Fi, to the laptop */

        if (++samples % 25 == 0)                   /* 5 Hz samples: every 5 s */
            print_cpu_load();
    }
}

/* ====================================================================== */
/* Set-up                                                                 */
/* ====================================================================== */

static void start_control_timer(void)
{
    const uint64_t period_us = (uint64_t)(s_cfg.control_period_s * 1e6f); // 0.010 s → 10000 µs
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

    // apply hte gptimer_* functions, and exit with a fatal error if it fails
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));
}


void app_main(void)
{
    car_config_default(&s_cfg);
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

    // initialize the hardware abstraction layer.
    hal_board_init();

    /* CORE_0: hard-realtime loop */
    xTaskCreatePinnedToCore(control_task, "control", 4096, NULL,
                            PRIO_CONTROL, &s_control_task, CORE_RT);
    xTaskCreatePinnedToCore(ranging_task, "ranging", 3072, NULL,
                            PRIO_RANGING, &s_ranging_task, CORE_RT);

    /* CORE_1: remote link + console + telemetry (may block/burst) */
    xTaskCreatePinnedToCore(rc_link_task,   "rc",        4096, s_command_q,
                            PRIO_RC,    NULL, CORE_AUX);
    xTaskCreatePinnedToCore(host_task,      "host",      4096, NULL,
                            PRIO_HOST,  NULL, CORE_AUX);
    xTaskCreatePinnedToCore(telemetry_task, "telemetry", 4096, NULL,
                            PRIO_TELEM, NULL, CORE_AUX);

    /* ISRs only after the tasks they notify exist */
    hal_ultrasonic_init(on_echo_edge, NULL);
    hal_bumper_init(on_bumper, NULL);
    start_control_timer();

}
