#include "distance.h"

#include "ultrasonic.h"
#include "esp_err.h"


#define MAX_DISTANCE_CM 500 // 5m max

#define TRIGGER_GPIO 5
#define ECHO_GPIO 18


float ultrasonic(void)
{
    ultrasonic_sensor_t sensor = {
        .trigger_pin = TRIGGER_GPIO,
        .echo_pin = ECHO_GPIO
    };

    ultrasonic_init(&sensor);

    float distance;
    esp_err_t res = ultrasonic_measure(&sensor, MAX_DISTANCE_CM, &distance);
    
    if (res != ESP_OK)
    {
        //Si no se puede medir la distancia, devuelve -1.0f como error
        return -1.0f; // Error
    }
    else
    {
        return (distance * 100);
    }
}