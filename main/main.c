/*
 * Embedded Systems Project — ESP32 application entry point.
 *
 * ESP-IDF runs on FreeRTOS: app_main() is the entry point spawned as a
 * task after the bootloader and system init. It may run work and return,
 * or loop forever; here we blink the on-board LED as a minimal skeleton.
 */

#include <stdio.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "app";

/* On-board LED on most ESP32 DevKit boards. Adjust for your hardware. */
#define LED_GPIO GPIO_NUM_2
#define BLINK_PERIOD_MS 1000

void app_main(void)
{
    ESP_LOGI(TAG, "Embedded Systems Project starting up");

    gpio_reset_pin(LED_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);

    bool led_on = false;
    while (1) {
        led_on = !led_on;
        gpio_set_level(LED_GPIO, led_on);
        ESP_LOGI(TAG, "LED %s", led_on ? "on" : "off");
        vTaskDelay(pdMS_TO_TICKS(BLINK_PERIOD_MS));
    }
}
