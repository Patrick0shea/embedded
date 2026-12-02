/*
 * Embedded Systems Project — 2-axis stabilising gimbal.
 *
 * A hard real-time control loop reads an inertial sensor and drives two
 * servos to keep a platform level, while lower-priority tasks stream
 * telemetry and accept host commands. The same code runs against real
 * hardware or an in-process physics model (see hal.h); the build variant
 * is chosen in CMakeLists.txt.
 *
 * Tasks (by priority):
 *   control    highest  200 Hz stabilisation loop, woken by a timer ISR
 *   host       medium   parses commands off the console (commands in)
 *   telemetry  lowest   prints status samples (data out)
 *
 * Inter-task messaging:
 *   command_q    host/button ISR -> control   (commands in)
 *   telemetry_q  control -> telemetry          (status/data out)
 */
#include <stdio.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "gimbal.h"
#include "hal.h"

static const char *TAG = "gimbal";

static TaskHandle_t  s_control_task;
static QueueHandle_t s_command_q;     /* host/button -> control (commands in) */
static QueueHandle_t s_telemetry_q;   /* control -> telemetry   (data out)    */

/* ====================================================================== */
/* Interrupt service routines                                             */
/* ====================================================================== */

#ifndef GIMBAL_SIM
/* Hardware-timer alarm at CONTROL_HZ. Does nothing but wake the control
 * task — all real work is deferred out of interrupt context. */
static bool IRAM_ATTR on_control_tick(gptimer_handle_t timer,
                                      const gptimer_alarm_event_data_t *edata,
                                      void *arg)
{
    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR(s_control_task, &hp);
    return hp == pdTRUE;
}
#endif

/* Button edge: queues a mode-cycle command and lets the control task
 * apply it. Kept trivial, as an ISR must be. */
static void IRAM_ATTR on_button(void *arg)
{
    const command_t cmd = { .type = CMD_CYCLE_MODE };
    BaseType_t hp = pdFALSE;
    xQueueSendFromISR(s_command_q, &cmd, &hp);
    portYIELD_FROM_ISR(hp);
}

/* ====================================================================== */
/* Control task — hard real-time, highest priority                        */
/* ====================================================================== */

typedef struct {
    float angle;      /* fused tilt estimate (deg) */
    float setpoint;   /* target angle (deg)        */
    float integ;      /* PID integral accumulator  */
    float prev_err;   /* for the derivative term   */
} axis_t;

#define KP         1.2f
#define KI         0.0f
#define KD         0.05f
#define COMP_ALPHA 0.98f   /* complementary filter: trust the gyro short-term */

/* One PID + complementary-filter step for a single axis. Returns the servo
 * angle needed to cancel the measured tilt. */
static float axis_step(axis_t *a, float acc_angle, float gyro_rate)
{
    a->angle = COMP_ALPHA * (a->angle + gyro_rate * CONTROL_DT)
             + (1.0f - COMP_ALPHA) * acc_angle;

    const float err   = a->setpoint - a->angle;
    a->integ         += err * CONTROL_DT;
    const float deriv = (err - a->prev_err) / CONTROL_DT;
    a->prev_err       = err;

    /* servo moves opposite the tilt to drive it back to the setpoint */
    float out = -(KP * err + KI * a->integ + KD * deriv);
    if (out >  SERVO_LIMIT_DEG) out =  SERVO_LIMIT_DEG;
    if (out < -SERVO_LIMIT_DEG) out = -SERVO_LIMIT_DEG;
    return out;
}

static void apply_command(const command_t *c, gimbal_mode_t *mode,
                          axis_t *pitch, axis_t *roll)
{
    switch (c->type) {
    case CMD_CYCLE_MODE: *mode = (*mode + 1) % GIMBAL_MODE_COUNT; break;
    case CMD_SET_MODE:   *mode = c->mode;                         break;
    case CMD_SET_PITCH:  pitch->setpoint = c->value;             break;
    case CMD_SET_ROLL:   roll->setpoint  = c->value;             break;
    }

    if (c->type == CMD_CYCLE_MODE || c->type == CMD_SET_MODE) {
        if (*mode == GIMBAL_LOCK) {            /* hold wherever we are now */
            pitch->setpoint = pitch->angle;
            roll->setpoint  = roll->angle;
        } else if (*mode == GIMBAL_LEVEL) {    /* hold horizontal          */
            pitch->setpoint = 0.0f;
            roll->setpoint  = 0.0f;
        }
        ESP_LOGI(TAG, "mode -> %d", (int)*mode);
    }
}

static void control_task(void *arg)
{
    axis_t        pitch = {0}, roll = {0};
    gimbal_mode_t mode  = GIMBAL_LEVEL;
    int           telem_div = 0;

    for (;;) {
        /* block until the timer ISR ticks */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        gpio_set_level(SCOPE_GPIO, 1);   /* --- timing-evidence pin HIGH --- */

        /* apply any pending commands without blocking */
        command_t cmd;
        while (xQueueReceive(s_command_q, &cmd, 0) == pdTRUE)
            apply_command(&cmd, &mode, &pitch, &roll);

        imu_sample_t s;
        hal_imu_read(&s);

        const float pc = axis_step(&pitch, s.acc_pitch_deg, s.gyro_pitch_dps);
        const float rc = axis_step(&roll,  s.acc_roll_deg,  s.gyro_roll_dps);

        /* FOLLOW: let the setpoint drift slowly toward the measured angle,
         * so slow pans pass through but fast jitter is still rejected */
        if (mode == GIMBAL_FOLLOW) {
            pitch.setpoint += 0.01f * (pitch.angle - pitch.setpoint);
            roll.setpoint  += 0.01f * (roll.angle  - roll.setpoint);
        }

        const servo_cmd_t out = { .pitch_deg = pc, .roll_deg = rc };
        hal_servo_write(&out);

        gpio_set_level(SCOPE_GPIO, 0);   /* --- timing-evidence pin LOW --- */

        /* hand a sample to telemetry ~20x/s; never block the control loop */
        if (++telem_div >= CONTROL_HZ / 20) {
            telem_div = 0;
            const telemetry_t t = {
                .mode            = mode,
                .pitch_angle_deg = pitch.angle, .roll_angle_deg = roll.angle,
                .pitch_servo_deg = pc,          .roll_servo_deg = rc,
            };
            xQueueSend(s_telemetry_q, &t, 0);   /* drop if full, don't wait */
        }
    }
}

/* ====================================================================== */
/* Telemetry task — lowest priority (data out)                            */
/* ====================================================================== */

static const char *mode_name(gimbal_mode_t m)
{
    switch (m) {
    case GIMBAL_LEVEL:  return "LEVEL";
    case GIMBAL_LOCK:   return "LOCK";
    case GIMBAL_FOLLOW: return "FOLLOW";
    default:            return "?";
    }
}

static void telemetry_task(void *arg)
{
    telemetry_t t;
    for (;;) {
        if (xQueueReceive(s_telemetry_q, &t, portMAX_DELAY) == pdTRUE) {
            /* integer degrees keep the output free of float-printf config */
            printf("[%-6s] pitch=%+4d servo=%+4d | roll=%+4d servo=%+4d\n",
                   mode_name(t.mode),
                   (int)lroundf(t.pitch_angle_deg), (int)lroundf(t.pitch_servo_deg),
                   (int)lroundf(t.roll_angle_deg),  (int)lroundf(t.roll_servo_deg));
        }
    }
}

/* ====================================================================== */
/* Host task — parses commands off the console/UART (commands in)         */
/* ====================================================================== */

static void host_task(void *arg)
{
    char line[64];
    for (;;) {
        if (fgets(line, sizeof line, stdin) == NULL) {
            clearerr(stdin);                 /* no input yet on this console */
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        command_t cmd;
        float v;
        if      (strncmp(line, "level",  5) == 0) cmd = (command_t){ .type = CMD_SET_MODE, .mode = GIMBAL_LEVEL };
        else if (strncmp(line, "lock",   4) == 0) cmd = (command_t){ .type = CMD_SET_MODE, .mode = GIMBAL_LOCK };
        else if (strncmp(line, "follow", 6) == 0) cmd = (command_t){ .type = CMD_SET_MODE, .mode = GIMBAL_FOLLOW };
        else if (sscanf(line, "pitch %f", &v) == 1) cmd = (command_t){ .type = CMD_SET_PITCH, .value = v };
        else if (sscanf(line, "roll %f",  &v) == 1) cmd = (command_t){ .type = CMD_SET_ROLL,  .value = v };
        else {
            printf("commands: level | lock | follow | pitch <deg> | roll <deg>\n");
            continue;
        }
        xQueueSend(s_command_q, &cmd, portMAX_DELAY);
    }
}

/* ====================================================================== */
/* Setup                                                                  */
/* ====================================================================== */

#ifdef GIMBAL_SIM
/* Under QEMU the emulated CPU is slow enough that the timer ISR can run
 * more than one period late; by then the auto-reloaded gptimer counter has
 * already passed the next alarm, and QEMU never fires it again — the loop
 * silently stops after a few ticks. esp_timer re-arms late alarms in
 * software, so the sim build ticks from it instead. (On hardware the ISR
 * latency is microseconds, so the board build keeps the gptimer ISR.) */
static void on_control_tick_sim(void *arg)
{
    xTaskNotifyGive(s_control_task);   /* runs in the esp_timer task */
}

static void start_control_timer(void)
{
    const esp_timer_create_args_t args = {
        .callback = on_control_tick_sim,
        .name     = "control",
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000000 / CONTROL_HZ));
}
#else
static void start_control_timer(void)
{
    gptimer_handle_t timer;
    const gptimer_config_t cfg = {
        .clk_src       = GPTIMER_CLK_SRC_DEFAULT,
        .direction     = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,                 /* 1 MHz -> 1 us ticks */
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &timer));

    const gptimer_event_callbacks_t cbs = { .on_alarm = on_control_tick };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &cbs, NULL));

    const gptimer_alarm_config_t alarm = {
        .reload_count               = 0,
        .alarm_count                = 1000000 / CONTROL_HZ,   /* period in us */
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    ESP_ERROR_CHECK(gptimer_start(timer));
}
#endif

static void configure_gpio(void)
{
    const gpio_config_t scope = {
        .pin_bit_mask = 1ULL << SCOPE_GPIO,
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&scope));

    const gpio_config_t button = {
        .pin_bit_mask = 1ULL << BUTTON_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&button));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(BUTTON_GPIO, on_button, NULL));
}

void app_main(void)
{
    ESP_LOGI(TAG, "2-axis gimbal starting (%d Hz control loop)", CONTROL_HZ);

    s_command_q   = xQueueCreate(8, sizeof(command_t));
    s_telemetry_q = xQueueCreate(8, sizeof(telemetry_t));

    hal_init();
    configure_gpio();

    xTaskCreate(control_task,   "control",   4096, NULL, PRIO_CONTROL, &s_control_task);
    xTaskCreate(telemetry_task, "telemetry", 4096, NULL, PRIO_TELEM,   NULL);
    xTaskCreate(host_task,      "host",      4096, NULL, PRIO_HOST,    NULL);

    start_control_timer();
}
