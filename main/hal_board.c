/*
 * Board HAL: FireBeetle ESP32 (DFR0478) wired into the ELEGOO Smart Robot
 * Car V4.0 shield in place of its Arduino UNO.
 *
 * Pin plan and the electrical reasoning behind it: docs/hardware.org.
 * Shield-side facts (pins, directions, servo range, gyro sign, battery
 * divider) come from ELEGOO's V4.0 firmware (DeviceDriverSet.*).
 *
 * Board revisions: ELEGOO shipped the shield with either a TB6612FNG or a
 * DRV8835 motor driver and either an MPU6050 or a QMI8658C gyro. Both
 * drivers take one direction pin + one PWM pin per side here (the DRV8835
 * simply ignores STBY); the gyro is detected at start-up. Nothing in
 * hal_board_init() aborts if a part is missing, so the board still boots and
 * logs what it found while the car is being wired up.
 *
 * Still to confirm on the real car (bring-up steps in docs/hardware.org):
 *   - direction pin HIGH = forward on both sides (as in ELEGOO's code)
 *   - pan servo: positive angle turns the sensor to the LEFT
 *   - gyro sign: turning left (CCW) reads positive
 */
#include "hal.h"

#include <math.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static const char *TAG = "hal_board";

/* ---- pin plan (docs/hardware.org, "Wiring") ------------------------------
 *  GPIO  Firebeetle label  ->  ELEGOO shield (old UNO pin)                 */
#define PIN_MOTOR_PWM_L   25   /* D2   -> D6  left PWM                       */
#define PIN_MOTOR_PWM_R   26   /* D3   -> D5  right PWM                      */
#define PIN_MOTOR_DIR_L   27   /* D4   -> D8  left direction                 */
#define PIN_MOTOR_DIR_R   13   /* D7   -> D7  right direction                */
#define PIN_MOTOR_STBY    17   /* LRCK -> D3  driver standby (TB6612 only)   */
#define PIN_US_TRIG       16   /* DI   -> D13 HC-SR04 trigger                */
#define PIN_US_ECHO       34   /* A2   <- D12 HC-SR04 echo, via 5V->3V3 divider */
#define PIN_SERVO_PAN      4   /* DO   -> D10 pan servo (Z axis)             */
#define PIN_I2C_SDA       21   /* SDA  -- A4/SDA gyro                        */
#define PIN_I2C_SCL       22   /* SCL  -- A5/SCL gyro                        */

/* Our final build has no gyro wired (SDA/SCL left free): skip the I2C bus
 * and the start-up calibration. Set to 1 if a gyro is fitted. Without one,
 * steering is open-loop: the heading controller sees a yaw of 0, so the
 * steering effort is proportional to the commanded heading. */
#ifndef CAR_HAS_GYRO
#define CAR_HAS_GYRO      0
#endif
#define PIN_BATT_ADC      35   /* A3   <- A3  battery divider (ADC1 ch 7)    */
#define PIN_BUMPER_L      18   /* SCK  <- left bumper switch to GND          */
#define PIN_BUMPER_R      19   /* MISO <- right bumper switch to GND         */
/* Avoid: GPIO 9/10 (Firebeetle D5/D6, wired to the flash chip), 0/2/5/12/15
 * (boot strapping), 1/3 (USB serial console). */

/* ---- motors: LEDC PWM ---------------------------------------------------- */
#define MOTOR_PWM_HZ    20000            /* above hearing; TB6612 <= 100 kHz */
#define MOTOR_PWM_BITS  LEDC_TIMER_10_BIT
#define MOTOR_PWM_MAX   ((1u << 10) - 1)
#define CH_MOTOR_L      LEDC_CHANNEL_0
#define CH_MOTOR_R      LEDC_CHANNEL_1

/* ---- servo: LEDC PWM at 50 Hz; ELEGOO drives it with 500..2400 us ------- */
#define SERVO_HZ        50
#define SERVO_MIN_US    500.0f           /* -90 deg */
#define SERVO_MAX_US    2400.0f          /* +90 deg */
#define SERVO_SIGN      1.0f             /* flip if +angle turns it right */
#define CH_SERVO        LEDC_CHANNEL_2

/* ---- gyro ---------------------------------------------------------------- */
#define MPU6050_WHO_AM_I   0x75          /* reads 0x68                       */
#define MPU6050_PWR_MGMT1  0x6B
#define MPU6050_CONFIG     0x1A
#define MPU6050_GYRO_ZOUT  0x47          /* big-endian, 131 LSB/dps @250dps  */
#define QMI8658_WHO_AM_I   0x00          /* reads 0x05                       */
#define QMI8658_CTRL1      0x02
#define QMI8658_CTRL3      0x04
#define QMI8658_CTRL7      0x08
#define QMI8658_GZ_L       0x3F          /* little-endian, 128 LSB/dps @256  */
/* ELEGOO's code negates the MPU6050 Z rate: the chip faces down on the
 * shield, so raw +Z is a right (clockwise) turn. Same assumption for the
 * QMI8658C until bring-up shows otherwise (docs/hardware.org, step 6). */
#define GYRO_SIGN          (-1.0f)

typedef enum { IMU_NONE, IMU_MPU6050, IMU_QMI8658 } imu_kind_t;

/* ---- battery: ELEGOO computes V = adc10 * 0.0375 * 1.08 on a 5 V ADC,
 * i.e. the shield divides the pack voltage by ~8.29 (8.4 V -> ~1.0 V). */
#define BATT_DIVIDER       8.29f

static i2c_master_dev_handle_t s_imu;
static imu_kind_t        s_imu_kind = IMU_NONE;
static char              s_imu_name[32] = "none";
static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_adc_cali;
static bool              s_adc_ok, s_adc_cali_ok;
static hal_echo_isr_t    s_echo_isr;
static void             *s_echo_arg;
static hal_bumper_isr_t  s_bump_isr;
static void             *s_bump_arg;
static bool              s_isr_service;

/* ====================================================================== */
/* Set-up                                                                 */
/* ====================================================================== */

/**
 * Initialize PWM components for motor, servo and channels.
 *
 * The motor's L and R control pins and the servo's control pin:
 *
 *  - Constructs LEDC timer configuraiton.
 *  - Constructs LEDC channel configuration.
 *  - Sets up LEDC channels for the motor and servo.
 *
 * For more details, see the espressif documentation:
 *  Timer Configuration: https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/ledc.html#ledc-api-configure-timer
 *  Channel Configuration: https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/ledc.html#ledc-api-configure-channel
 *  PWM Signal: https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/ledc.html#ledc-api-change-pwm-signal
 *
 * */
static void pwm_init(void)
{
    // LEDC_TIMER_0 - Associated with the motor.
    const ledc_timer_config_t motor_t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = MOTOR_PWM_BITS, .freq_hz = MOTOR_PWM_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&motor_t));

    // LEDC_TIMER_1 - Associated with the servo.
    const ledc_timer_config_t servo_t = {
        .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_1,
        .duty_resolution = LEDC_TIMER_16_BIT, .freq_hz = SERVO_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&servo_t));

    // Configuration for channels for the motor's L and R speed control
    // pins, and for the servo pan.
    const ledc_channel_config_t ch[] = {
        { .gpio_num = PIN_MOTOR_PWM_L, .speed_mode = LEDC_LOW_SPEED_MODE,
          .channel = CH_MOTOR_L, .timer_sel = LEDC_TIMER_0, .duty = 0 },
        { .gpio_num = PIN_MOTOR_PWM_R, .speed_mode = LEDC_LOW_SPEED_MODE,
          .channel = CH_MOTOR_R, .timer_sel = LEDC_TIMER_0, .duty = 0 },
        { .gpio_num = PIN_SERVO_PAN,   .speed_mode = LEDC_LOW_SPEED_MODE,
          .channel = CH_SERVO,   .timer_sel = LEDC_TIMER_1, .duty = 0 },
    };
    for (size_t i = 0; i < sizeof ch / sizeof ch[0]; i++)
        ESP_ERROR_CHECK(ledc_channel_config(&ch[i]));
}

static bool reg_read(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(s_imu, &reg, 1, buf, n, 20) == ESP_OK;
}

static bool reg_write(uint8_t reg, uint8_t val)
{
    const uint8_t b[2] = { reg, val };
    return i2c_master_transmit(s_imu, b, 2, 20) == ESP_OK;
}

static bool attach_imu(i2c_master_bus_handle_t bus, uint8_t addr)
{
    const i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr, .scl_speed_hz = 400000,
    };
    return i2c_master_bus_add_device(bus, &dev, &s_imu) == ESP_OK;
}

/**
 * Initialize the IMU (Inertial Measurement Unit).
 * */
static void imu_init(void)
{
    // Construct master bus configuration.
    // Master bus uses the i2c (Inter-Integrated Circuit) serial protocol
    // so this initilaization invoves.
    // SDA - serial data line
    // SCL - serial clock line
    const i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT, .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .glitch_ignore_cnt = 7,
        /* the shield's gyro board has its own pull-ups: see hardware.org */
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus init failed");
        return;
    }


    static const uint8_t mpu_addr[] = { 0x68, 0x69 }; // motion processing unit
    static const uint8_t qmi_addr[] = { 0x6B, 0x6A }; // QMI8658 - 6 axis IMU.
    uint8_t id = 0;

    for (size_t i = 0; i < 2 && s_imu_kind == IMU_NONE; i++) {
        if (i2c_master_probe(bus, mpu_addr[i], 20) != ESP_OK || !attach_imu(bus, mpu_addr[i]))
            continue;
        if (reg_read(MPU6050_WHO_AM_I, &id, 1) && (id == 0x68 || id == 0x69 || id == 0x70)) {
            reg_write(MPU6050_PWR_MGMT1, 0x00);    /* wake up             */
            reg_write(MPU6050_CONFIG, 0x03);       /* ~44 Hz low-pass     */
            s_imu_kind = IMU_MPU6050;
            snprintf(s_imu_name, sizeof s_imu_name, "MPU6050 @0x%02X (id 0x%02X)", mpu_addr[i], id);
        } else {
            i2c_master_bus_rm_device(s_imu);
        }
    }
    for (size_t i = 0; i < 2 && s_imu_kind == IMU_NONE; i++) {
        if (i2c_master_probe(bus, qmi_addr[i], 20) != ESP_OK || !attach_imu(bus, qmi_addr[i]))
            continue;
        if (reg_read(QMI8658_WHO_AM_I, &id, 1) && id == 0x05) {
            reg_write(QMI8658_CTRL1, 0x40);        /* register auto-increment  */
            reg_write(QMI8658_CTRL3, 0x45);        /* +/-256 dps, 250 Hz       */
            reg_write(QMI8658_CTRL7, 0x02);        /* gyro on                  */
            s_imu_kind = IMU_QMI8658;
            snprintf(s_imu_name, sizeof s_imu_name, "QMI8658C @0x%02X", qmi_addr[i]);
        } else {
            i2c_master_bus_rm_device(s_imu);
        }
    }
    if (s_imu_kind == IMU_NONE)
        ESP_LOGE(TAG, "no gyro found on I2C (MPU6050 0x68/69, QMI8658C 0x6A/6B)");
    else
        ESP_LOGI(TAG, "gyro: %s", s_imu_name);
}

static void battery_init(void)
{
    const adc_oneshot_unit_init_cfg_t unit = { .unit_id = ADC_UNIT_1 };
    if (adc_oneshot_new_unit(&unit, &s_adc) != ESP_OK)
        return;
    const adc_oneshot_chan_cfg_t ch = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT };
    s_adc_ok = adc_oneshot_config_channel(s_adc, ADC_CHANNEL_7, &ch) == ESP_OK;   /* GPIO35 */
    const adc_cali_line_fitting_config_t cal = {
        .unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    s_adc_cali_ok = adc_cali_create_scheme_line_fitting(&cal, &s_adc_cali) == ESP_OK;
}

static void isr_service(void)
{
    if (!s_isr_service)
        s_isr_service = gpio_install_isr_service(0) == ESP_OK;
}

void hal_board_init(void)
{
    const gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_MOTOR_DIR_L) | (1ULL << PIN_MOTOR_DIR_R) |
                        (1ULL << PIN_MOTOR_STBY) | (1ULL << PIN_US_TRIG),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(PIN_US_TRIG, 0);
    gpio_set_level(PIN_MOTOR_STBY, 1);            /* driver active: 0 duty = brake */


    pwm_init();
    if (CAR_HAS_GYRO)
        imu_init();
    else
        ESP_LOGI(TAG, "gyro: not fitted (CAR_HAS_GYRO=0), steering open-loop");
    battery_init();
    isr_service();
    ESP_LOGI(TAG, "board HAL ready, battery %.2f V", (double)hal_battery_volts());
}

/* ====================================================================== */
/* Motors                                                                 */
/* ====================================================================== */

static void motor_side(ledc_channel_t ch, int dir_pin, float duty)
{
    if (duty > 1.0f)  duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;
    gpio_set_level(dir_pin, duty >= 0.0f);        /* HIGH = forward (ELEGOO) */
    const float mag = fabsf(duty);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, (uint32_t)(mag * MOTOR_PWM_MAX));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);   /* PWM 0 -> short brake */
}

void hal_motor_set(float left, float right)
{
    motor_side(CH_MOTOR_L, PIN_MOTOR_DIR_L, left);
    motor_side(CH_MOTOR_R, PIN_MOTOR_DIR_R, right);
}

/* ====================================================================== */
/* Ultrasonic                                                             */
/* ====================================================================== */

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
        .mode = GPIO_MODE_INPUT,                  /* input-only pin; divider sets low */
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&echo));
    isr_service();
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_US_ECHO, echo_gpio_isr, NULL));
}

void hal_ultrasonic_trigger(void)
{
    gpio_set_level(PIN_US_TRIG, 1);
    esp_rom_delay_us(10);                         /* HC-SR04 needs >= 10 us */
    gpio_set_level(PIN_US_TRIG, 0);
}

/* ====================================================================== */
/* Gyro                                                                   */
/* ====================================================================== */

float hal_gyro_yaw_dps(void)
{
    uint8_t raw[2];
    switch (s_imu_kind) {
    case IMU_MPU6050:
        if (!reg_read(MPU6050_GYRO_ZOUT, raw, 2))
            return 0.0f;
        return GYRO_SIGN * (float)(int16_t)((raw[0] << 8) | raw[1]) / 131.0f;
    case IMU_QMI8658:
        if (!reg_read(QMI8658_GZ_L, raw, 2))
            return 0.0f;
        return GYRO_SIGN * (float)(int16_t)((raw[1] << 8) | raw[0]) / 128.0f;
    default:
        return 0.0f;
    }
}

bool hal_gyro_present(void)
{
    return s_imu_kind != IMU_NONE;
}

const char *hal_imu_name(void)
{
    return s_imu_name;
}

/* ====================================================================== */
/* Pan servo                                                              */
/* ====================================================================== */

void hal_pan_set_deg(float deg)
{
    deg *= SERVO_SIGN;
    if (deg > 90.0f)  deg = 90.0f;
    if (deg < -90.0f) deg = -90.0f;
    const float us = SERVO_MIN_US + (deg + 90.0f) / 180.0f * (SERVO_MAX_US - SERVO_MIN_US);
    const uint32_t duty = (uint32_t)(us / (1e6f / SERVO_HZ) * 65535.0f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_SERVO, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_SERVO);
}

/* ====================================================================== */
/* Bumper                                                                 */
/* ====================================================================== */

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
        .pull_up_en = GPIO_PULLUP_ENABLE,         /* switch closes to GND */
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&sw));
    isr_service();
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

/* ====================================================================== */
/* Battery                                                                */
/* ====================================================================== */

float hal_battery_volts(void)
{
    if (!s_adc_ok)
        return NAN;
    int raw = 0, mv = 0;
    if (adc_oneshot_read(s_adc, ADC_CHANNEL_7, &raw) != ESP_OK)
        return NAN;
    if (s_adc_cali_ok)
        adc_cali_raw_to_voltage(s_adc_cali, raw, &mv);
    else
        mv = raw * 3300 / 4095;                   /* rough, uncalibrated */
    return (float)mv * 1e-3f * BATT_DIVIDER;
}
