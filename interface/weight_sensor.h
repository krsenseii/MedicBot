#ifndef WEIGHT_SENSOR_H
#define WEIGHT_SENSOR_H

#include <stdbool.h>

void weight_init(void);

void weight_tare(void);

bool weight_calibrate(float known_weight_g);

float weight_read_grams(void);

bool weight_detect(bool *present);

#endif // WEIGHT_SENSOR_H
