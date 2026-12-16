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


#define MAX_DISTANCE_M 5.0f
#define MAX_DISTANCE_CM 500 // 5 m, devuelto como cm

#define TRIGGER_GPIO GPIO_NUM_5
#define ECHO_GPIO GPIO_NUM_23 // GPIO18 está reservado para SDA de la MPU6050.

static const char *TAG = "DISTANCE_SENSOR";
static ultrasonic_sensor_t sensor = {
    .trigger_pin = TRIGGER_GPIO,
    .echo_pin = ECHO_GPIO
};

void distance_init(void) // (mantén el tipo de retorno que tengas en distance.h)
{
    ultrasonic_init(&sensor);
}

float read_ultrasonic(void) // (mantén la firma que tengas en distance.h)
{
    float distance = 0.0f;
    esp_err_t res = ultrasonic_measure(&sensor, MAX_DISTANCE_M, &distance);

    // Sin eco dentro del alcance máximo significa que no hay obstáculo medible
    // en los próximos 5 m. Un fallo de ping, en cambio, deja la lectura inválida.
    if (res == ESP_ERR_ULTRASONIC_ECHO_TIMEOUT) {
        return (float)MAX_DISTANCE_CM;
    }
    if (res != ESP_OK) {
        return -1.0f;
    }

    return distance * 100.0f;
}
