// ===========================
// Bibliotecas privadas
// ===========================

#include "infrared.h"

// ===========================
// Bibliotecas publicas
// ===========================

#include "driver/gpio.h"
#include <stdbool.h>
#include "esp_log.h"

#define IR_SENSOR_GPIO GPIO_NUM_4

static const char *TAG = "INFRARED_SENSOR";

void infrared_init(void)
{
    // Configure the GPIO pin as an input
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << IR_SENSOR_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
}

bool read_infrared(void)
{
    int sensor_state = gpio_get_level(IR_SENSOR_GPIO);
    return sensor_state == 1; // Return true if black line detected, false otherwise
    ESP_LOGI(TAG, "Estado del sensor infrarrojo: %s", sensor_state ? "Línea negra detectada" : "No hay línea negra");
}
