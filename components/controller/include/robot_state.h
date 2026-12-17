#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

#include <stdbool.h>
#include <stdint.h>
#include "imu.h"

typedef struct {
    float ultrasonido;
    float imu;
    bool infrarrojo;
    bool peso;
    uint8_t iotcontador;
    int64_t timestamp_us;
} datos_sensor_t;

#endif
