#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "robot_state.h"

void motor_controller_init(void);
void motor_controller_stop(void);
bool controller_retorno(datos_sensor_t datos);
bool controller_peticion(datos_sensor_t datos, uint8_t estanteria);

#endif // MOTOR_CONTROLLER_H
