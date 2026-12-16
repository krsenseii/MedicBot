#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdbool.h>
#include <stdint.h>
#include "imu.h"

typedef struct {
    float ultrasonido;
    imu_t imu;
    bool ultrasonido_valido;
    bool imu_valido;
    bool infrarrojo;
    bool peso;
    uint8_t infracontador;
    int64_t timestamp_us;
} datos_sensor_t;

#endif
