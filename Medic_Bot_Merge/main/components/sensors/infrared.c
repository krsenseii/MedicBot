#include "infrared.h"

#include "driver/gpio.h"
#include <stdbool.h>

#define IR_SENSOR_GPIO GPIO_NUM_4

bool infrared(void)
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

    // 2. Read the sensor state
    int sensor_state = gpio_get_level(IR_SENSOR_GPIO);

    // Typical TCRT5000 logic: 1 = Black Line (no reflection), 0 = White Floor
    if (sensor_state == 1) {
        return true; // Black line detected
    } else {
        return false; // Surface is clear (White)
    }
}
