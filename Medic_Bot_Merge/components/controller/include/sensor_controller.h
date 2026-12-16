#ifndef SENSOR_CONTROLLER_H
#define SENSOR_CONTROLLER_H
#include "esp_err.h"
#include "robot_state.h"

esp_err_t sensor_controller_init(void);
void sensor_controller_task(datos_sensor_t *datos);
void sensor_controller_read_weight(bool *present);

#endif // SENSOR_CONTROLLER_H
