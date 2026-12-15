// ===========================
// Bibliotecas privadas
// ===========================

#include "distance.h"

// ===========================
// Bibliotecas publicas
// ===========================

#include "ultrasonic.h"
#include "esp_err.h"
#include "esp_log.h"


#define MAX_DISTANCE_CM 500 // 5m max

#define TRIGGER_GPIO GPIO_NUM_5
#define ECHO_GPIO GPIO_NUM_18

static const char *TAG = "DISTANCE_SENSOR";

void distance_init(void)
{
    ultrasonic_sensor_t sensor = {
        .trigger_pin = TRIGGER_GPIO,
        .echo_pin = ECHO_GPIO
    };

    ultrasonic_init(&sensor);
}

float read_ultrasonic(void)
{
    float distance;
    esp_err_t res = ultrasonic_measure(&sensor, MAX_DISTANCE_CM, &distance);
    res != ESP_OK ? -1.0f : (distance * 100);
    ESP_LOGI(TAG, "Distancia medida: %.2f cm", distance);
}