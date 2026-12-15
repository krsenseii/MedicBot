#ifndef MOTOR_CONTROLLER_H
#define MOTOR_CONTROLLER_H

void motor_controller_init(void);
void controller_retorno(datos_sensor_t datos);
void controller_peticion(datos_sensor_t datos, uint8_t estanteria);

#endif // MOTOR_CONTROLLER_H