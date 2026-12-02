/*
 * Board HAL for the ELEGOO Smart Robot Car V4.0 (compiled unless CAR_SIM).
 *
 * STATUS: structural stubs. Driver set-up follows the V4.0 hardware
 * (TB6612FNG H-bridge with one direction pin per side, HC-SR04, SG90,
 * MPU6050 on I2C) but every pin number below is a placeholder.
 *
 * TODO before first power-up:
 *   - real pin numbers for the Firebeetle-ESP32 wiring (all PIN_* below)
 *   - HC-SR04 ECHO is a 5 V signal: add a divider/level shifter
 *   - confirm the TB6612 short-brake behaviour at PWM = 0 on the shield
 *   - confirm the MPU6050 Z-axis sign (CCW must read positive)
 */
#include "hal.h"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static const char *TAG = "hal_board";

/* ---- pins: ALL TODO (placeholders that merely compile) ------------------ */
#define PIN_MOTOR_PWM_L   25   /* TODO TB6612 PWMA                       */
#define PIN_MOTOR_DIR_L   26   /* TODO TB6612 AIN1                       */
#define PIN_MOTOR_PWM_R   27   /* TODO TB6612 PWMB                       */
#define PIN_MOTOR_DIR_R   14   /* TODO TB6612 BIN1                       */
#define PIN_MOTOR_STBY    12   /* TODO TB6612 STBY                       */
#define PIN_US_TRIG       13   /* TODO HC-SR04 TRIG                      */
#define PIN_US_ECHO       35   /* TODO HC-SR04 ECHO (5 V -> level shift!) */
#define PIN_SERVO_PAN     15   /* TODO SG90 signal                       */
#define PIN_BUMPER_L      32   /* TODO left switch, active low           */
#define PIN_BUMPER_R      33   /* TODO right switch, active low          */
#define PIN_I2C_SDA       21   /* TODO MPU6050                           */
#define PIN_I2C_SCL       22   /* TODO MPU6050                           */

/* ---- motors: LEDC PWM ---------------------------------------------------- */
#define MOTOR_PWM_HZ    20000
#define MOTOR_PWM_BITS  LEDC_TIMER_10_BIT
#define MOTOR_PWM_MAX   ((1u << 10) - 1)
#define CH_MOTOR_L      LEDC_CHANNEL_0
#define CH_MOTOR_R      LEDC_CHANNEL_1

/* ---- servo: LEDC PWM at 50 Hz -------------------------------------------- */
#define SERVO_HZ        50
#define SERVO_MIN_US    500      /* -90 deg (SG90)  */
#define SERVO_MAX_US    2500     /* +90 deg         */
#define CH_SERVO        LEDC_CHANNEL_2

/* ---- MPU6050 ------------------------------------------------------------- */
#define MPU6050_ADDR       0x68
#define MPU6050_PWR_MGMT1  0x6B
#define MPU6050_CONFIG     0x1A
#define MPU6050_GYRO_ZOUT  0x47
#define MPU6050_LSB_DPS    131.0f   /* +/-250 deg/s range */

static i2c_master_dev_handle_t s_imu;
static hal_echo_isr_t   s_echo_isr;
static void            *s_echo_arg;
static hal_bumper_isr_t s_bump_isr;
static void            *s_bump_arg;

static void pwm_init(void)
{
    const ledc_timer_config_t motor_t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = MOTOR_PWM_BITS, .freq_hz = MOTOR_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&motor_t));
    const ledc_timer_config_t servo_t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_1,
        .duty_resolution = LEDC_TIMER_16_BIT, .freq_hz = SERVO_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&servo_t));

    const ledc_channel_config_t ch[] = {
        { .gpio_num = PIN_MOTOR_PWM_L, .speed_mode = LEDC_LOW_SPEED_MODE,
          .channel = CH_MOTOR_L, .timer_sel = LEDC_TIMER_0 },
        { .gpio_num = PIN_MOTOR_PWM_R, .speed_mode = LEDC_LOW_SPEED_MODE,
          .channel = CH_MOTOR_R, .timer_sel = LEDC_TIMER_0 },
        { .gpio_num = PIN_SERVO_PAN,   .speed_mode = LEDC_LOW_SPEED_MODE,
          .channel = CH_SERVO,   .timer_sel = LEDC_TIMER_1 },
    };
    for (size_t i = 0; i < sizeof ch / sizeof ch[0]; i++)
        ESP_ERROR_CHECK(ledc_channel_config(&ch[i]));
}

static void imu_init(void)
{
    const i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT, .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR, .scl_speed_hz = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &s_imu));

    const uint8_t wake[2] = { MPU6050_PWR_MGMT1, 0x00 };   /* leave sleep   */
    const uint8_t dlpf[2] = { MPU6050_CONFIG, 0x03 };      /* ~44 Hz DLPF   */
    ESP_ERROR_CHECK(i2c_master_transmit(s_imu, wake, 2, 100));
    ESP_ERROR_CHECK(i2c_master_transmit(s_imu, dlpf, 2, 100));
}

void hal_init(void)
{
    const gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_DIR_L) | (1ULL << PIN_MOTOR_DIR_R) |
                        (1ULL << PIN_MOTOR_STBY) | (1ULL << PIN_US_TRIG),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(PIN_MOTOR_STBY, 1);            /* H-bridge enabled */

    pwm_init();
    imu_init();
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_LOGW(TAG, "board HAL with PLACEHOLDER pins - see TODOs in hal_board.c");
}

/* ---- motors ------------------------------------------------------------- */

static void motor_side(ledc_channel_t ch, int dir_pin, float duty)
{
    if (duty > 1.0f)  duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;
    gpio_set_level(dir_pin, duty >= 0.0f);
    const float mag = duty < 0.0f ? -duty : duty;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, (uint32_t)(mag * MOTOR_PWM_MAX));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);  /* PWM 0 -> TB6612 short brake */
}

void hal_motor_set(float left, float right)
{
    motor_side(CH_MOTOR_L, PIN_MOTOR_DIR_L, left);
    motor_side(CH_MOTOR_R, PIN_MOTOR_DIR_R, right);
}

/* ---- ultrasonic ------------------------------------------------------------ */

/* GPIO ISR on both echo edges: time-stamp and hand straight to the firmware. */
static void IRAM_ATTR echo_gpio_isr(void *arg)
{
    const int64_t t = esp_timer_get_time();
    if (s_echo_isr)
        s_echo_isr(gpio_get_level(PIN_US_ECHO), t, s_echo_arg);
}

void hal_ultrasonic_init(hal_echo_isr_t isr, void *arg)
{
    s_echo_isr = isr;
    s_echo_arg = arg;
    const gpio_config_t echo = {
        .pin_bit_mask = 1ULL << PIN_US_ECHO,
        .mode = GPIO_MODE_INPUT,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&echo));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_US_ECHO, echo_gpio_isr, NULL));
}

void hal_ultrasonic_trigger(void)
{
    gpio_set_level(PIN_US_TRIG, 1);
    esp_rom_delay_us(10);                      /* HC-SR04 needs >= 10 us */
    gpio_set_level(PIN_US_TRIG, 0);
}

/* ---- gyro ------------------------------------------------------------------ */

float hal_gyro_yaw_dps(void)
{
    const uint8_t reg = MPU6050_GYRO_ZOUT;
    uint8_t raw[2];
    if (i2c_master_transmit_receive(s_imu, &reg, 1, raw, 2, 10) != ESP_OK)
        return 0.0f;                           /* TODO: report sensor fault */
    const int16_t gz = (int16_t)((raw[0] << 8) | raw[1]);
    return (float)gz / MPU6050_LSB_DPS;
}

/* ---- pan servo --------------------------------------------------------------- */

void hal_pan_set_deg(float deg)
{
    if (deg > 90.0f)  deg = 90.0f;
    if (deg < -90.0f) deg = -90.0f;
    const float us = SERVO_MIN_US + (deg + 90.0f) / 180.0f * (SERVO_MAX_US - SERVO_MIN_US);
    const uint32_t duty = (uint32_t)(us / (1e6f / SERVO_HZ) * 65535.0f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_SERVO, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_SERVO);
}

/* ---- bumper ------------------------------------------------------------------ */

static void IRAM_ATTR bumper_gpio_isr(void *arg)
{
    if (s_bump_isr)
        s_bump_isr(s_bump_arg);
}

void hal_bumper_init(hal_bumper_isr_t isr, void *arg)
{
    s_bump_isr = isr;
    s_bump_arg = arg;
    const gpio_config_t sw = {
        .pin_bit_mask = (1ULL << PIN_BUMPER_L) | (1ULL << PIN_BUMPER_R),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,       /* TODO: 32/33 have pull-ups; 34-39 do not */
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&sw));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BUMPER_L, bumper_gpio_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_BUMPER_R, bumper_gpio_isr, NULL));
}

uint8_t hal_bumper_read(void)
{
    uint8_t b = 0;
    if (gpio_get_level(PIN_BUMPER_L) == 0) b |= HAL_BUMPER_LEFT;
    if (gpio_get_level(PIN_BUMPER_R) == 0) b |= HAL_BUMPER_RIGHT;
    return b;
}
