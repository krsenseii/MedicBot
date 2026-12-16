#include "sensor_controller.h"

#include <math.h>

#include "distance.h"
#include "esp_timer.h"
#include "imu.h"
#include "infrared.h"
#include "weight_sensor.h"

esp_err_t sensor_controller_init(void)
{
    weight_init();
    distance_init();
    infrared_init();

    esp_err_t err = imu_init();
    if (err == ESP_OK) {
        // El controlador mantiene el rumbo que tenga el robot al arrancar.
        imu_reset_yaw();
    }
    return err;
}

void sensor_controller_task(datos_sensor_t *datos)
{
    if (datos == NULL) {
        return;
    }

    datos->ultrasonido = read_ultrasonic();
    datos->ultrasonido_valido = isfinite(datos->ultrasonido) && datos->ultrasonido >= 0.0f;
    datos->infrarrojo = read_infrared();

    imu_t lectura_imu = {0};
    if (imu_read(&lectura_imu) == ESP_OK) {
        datos->imu = lectura_imu;
        datos->imu_valido = true;
    } else {
        datos->imu_valido = false;
    }

    datos->timestamp_us = esp_timer_get_time();
}

void sensor_controller_read_weight(bool *present)
{
    if (present != NULL) {
        (void)weight_detect(present);
    }
}
