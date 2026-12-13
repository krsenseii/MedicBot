#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define IR_SENSOR_GPIO GPIO_NUM_4

static const char *TAG = "LINE_SENSOR";

void app_main(void)
{
    // 1. Configure the GPIO pin as an input
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << IR_SENSOR_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);

    ESP_LOGI(TAG, "IR Line Sensor Initialized on GPIO %d", IR_SENSOR_GPIO);

    while (1) {
        // 2. Read the sensor state
        int sensor_state = gpio_get_level(IR_SENSOR_GPIO);

        // Typical TCRT5000 logic: 1 = Black Line (no reflection), 0 = White Floor
        if (sensor_state == 1) {
            ESP_LOGI(TAG, "Black line detected!");
        } else {
            ESP_LOGI(TAG, "Surface is clear (White)");
        }

        // Poll every 50ms
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
