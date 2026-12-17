#include "sensor_controller.h"

#include <math.h>

#include "distance.h"
#include "esp_timer.h"
#include "imu.h"
#include "infrared.h"
#include "weight_sensor.h"

void sensor_controller_init(void)
{
    weight_init();
    distance_init();
    infrared_init();
    imu_init();
}

void sensor_controller_task(datos_sensor_t *datos)
{
    if (datos == NULL) {
        return;
    }

    datos->ultrasonido = read_ultrasonic();
    datos->ultrasonido_valido = isfinite(datos->ultrasonido) && datos->ultrasonido >= 0.0f;
    datos->infrarrojo = read_infrared();
    datos->imu = imu_read_rotation_z();
    datos->timestamp_us = esp_timer_get_time();
}

void sensor_controller_read_weight(bool *present)
{
    if (present != NULL) {
        (void)weight_detect(present);
    }
}
