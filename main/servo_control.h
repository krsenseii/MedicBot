#pragma once

#include <stdint.h>
#include "esp_err.h"

#define SERVO_CONTROL_NUM_SERVOS 3

/** Inicializa los tres canales MCPWM y coloca las compuertas en cerrado. */
esp_err_t servo_control_init(void);

/** Abre la compuerta asociada al compartimento 1..3. */
esp_err_t servo_control_open(uint8_t compartment);

/** Cierra la compuerta asociada al compartimento 1..3. */
esp_err_t servo_control_close(uint8_t compartment);
