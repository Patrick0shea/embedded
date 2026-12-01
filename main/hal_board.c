/*
 * Board HAL (compiled unless GIMBAL_SIM is defined).
 *
 * Real peripherals: an MPU6050 inertial sensor on the I2C bus, and two
 * hobby servos driven by LEDC PWM. This file is never compiled into the
 * software-in-the-loop build, so it may freely use the ESP-IDF drivers.
 */
#include "hal.h"

#include <math.h>

#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "hal_board";

/* ---- MPU6050 inertial sensor over I2C -------------------------------- */
#define MPU6050_ADDR       0x68
#define MPU6050_PWR_MGMT1  0x6B
#define MPU6050_ACCEL_XOUT 0x3B

static i2c_master_dev_handle_t s_imu;

static void imu_write_reg(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    ESP_ERROR_CHECK(i2c_master_transmit(s_imu, buf, sizeof buf, 100));
}

/* ---- Servos on LEDC PWM ---------------------------------------------- */
#define SERVO_FREQ_HZ    50
#define SERVO_MIN_US     1000   /* pulse width at -SERVO_LIMIT_DEG */
#define SERVO_MAX_US     2000   /* pulse width at +SERVO_LIMIT_DEG */
#define SERVO_PERIOD_US  (1000000 / SERVO_FREQ_HZ)
#define CH_PITCH         LEDC_CHANNEL_0
#define CH_ROLL          LEDC_CHANNEL_1

static uint32_t angle_to_duty(float deg)
{
    if (deg >  SERVO_LIMIT_DEG) deg =  SERVO_LIMIT_DEG;
    if (deg < -SERVO_LIMIT_DEG) deg = -SERVO_LIMIT_DEG;
    const float frac = (deg + SERVO_LIMIT_DEG) / (2.0f * SERVO_LIMIT_DEG);   /* 0..1 */
    const float us   = SERVO_MIN_US + frac * (SERVO_MAX_US - SERVO_MIN_US);
    const float full = (float)((1u << 16) - 1);                             /* 16-bit */
    return (uint32_t)(us / (float)SERVO_PERIOD_US * full);
}

void hal_init(void)
{
    /* I2C master bus + MPU6050 device */
    const i2c_master_bus_config_t bus_cfg = {
        .clk_source                   = I2C_CLK_SRC_DEFAULT,
        .i2c_port                     = I2C_NUM_0,
        .sda_io_num                   = IMU_I2C_SDA_GPIO,
        .scl_io_num                   = IMU_I2C_SCL_GPIO,
        .glitch_ignore_cnt            = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = MPU6050_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &s_imu));
    imu_write_reg(MPU6050_PWR_MGMT1, 0x00);   /* wake from sleep */

    /* LEDC timer + two servo channels */
    const ledc_timer_config_t tcfg = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .timer_num       = LEDC_TIMER_0,
        .duty_resolution = LEDC_TIMER_16_BIT,
        .freq_hz         = SERVO_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tcfg));

    const ledc_channel_config_t chans[] = {
        { .gpio_num = SERVO_PITCH_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE,
          .channel = CH_PITCH, .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0 },
        { .gpio_num = SERVO_ROLL_GPIO,  .speed_mode = LEDC_LOW_SPEED_MODE,
          .channel = CH_ROLL,  .timer_sel = LEDC_TIMER_0, .duty = 0, .hpoint = 0 },
    };
    for (int i = 0; i < 2; i++)
        ESP_ERROR_CHECK(ledc_channel_config(&chans[i]));

    ESP_LOGI(TAG, "board HAL ready (MPU6050 + 2x servo)");
}

void hal_imu_read(imu_sample_t *out)
{
    const uint8_t reg = MPU6050_ACCEL_XOUT;
    uint8_t raw[14];
    if (i2c_master_transmit_receive(s_imu, &reg, 1, raw, sizeof raw, 100) != ESP_OK) {
        *out = (imu_sample_t){0};
        return;
    }

    const int16_t ax = (int16_t)((raw[0]  << 8) | raw[1]);
    const int16_t ay = (int16_t)((raw[2]  << 8) | raw[3]);
    const int16_t az = (int16_t)((raw[4]  << 8) | raw[5]);
    const int16_t gx = (int16_t)((raw[8]  << 8) | raw[9]);
    const int16_t gy = (int16_t)((raw[10] << 8) | raw[11]);

    const float deg = 57.29578f;                         /* rad -> deg      */
    const float axf = ax / 16384.0f;                     /* +/-2 g range    */
    const float ayf = ay / 16384.0f;
    const float azf = az / 16384.0f;

    out->acc_pitch_deg  = atan2f(-axf, sqrtf(ayf * ayf + azf * azf)) * deg;
    out->acc_roll_deg   = atan2f( ayf, azf) * deg;
    out->gyro_pitch_dps = gy / 131.0f;                   /* +/-250 dps range */
    out->gyro_roll_dps  = gx / 131.0f;
}

void hal_servo_write(const servo_cmd_t *cmd)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_PITCH, angle_to_duty(cmd->pitch_deg));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_PITCH);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_ROLL, angle_to_duty(cmd->roll_deg));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_ROLL);
}
