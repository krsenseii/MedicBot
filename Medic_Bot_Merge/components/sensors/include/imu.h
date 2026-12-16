#ifndef IMU_H
#define IMU_H
#pragma once

#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    float aceleracion_x; // En g (o m/s^2 si multiplicas por 9.81f)
    float aceleracion_y; // En g (o m/s^2 si multiplicas por 9.81f)
    float rotacion_z;    // Velocidad angular del eje Z en grados/s
    float rumbo_z_deg;   // Ángulo integrado del eje Z; útil para trayectos cortos
} imu_t;

esp_err_t imu_init(void);
esp_err_t imu_calibrate(void);
esp_err_t imu_read(imu_t *out);

// Helpers opcionales por si algún controlador lee campo a campo
float imu_read_acceleration_x(void);
float imu_read_acceleration_y(void);
float imu_read_rotation_z(void);
void imu_reset_yaw(void);

#endif // IMU_H
