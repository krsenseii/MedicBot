#include "servo_control.h"

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_log.h"

static const char *TAG = "MEDICBOT_SERVO";

// Señal típica de servo: 50 Hz, periodo de 20 ms.
// Ajusta estos pulsos según la ficha técnica del servo que estés utilizando.
#define SERVO_MIN_PULSE_US       500
#define SERVO_MAX_PULSE_US       2500
#define SERVO_TIMEBASE_HZ       1000000
#define SERVO_PERIOD_TICKS      20000

// Se usa el grupo MCPWM 0 y un operador por servo.
// Para una ESP32 clásica, el grupo 0 dispone de tres operadores.
#define SERVO_MCPWM_GROUP       0

// Calibración inicial. Los ángulos son relativos (-90..90).
// Si el servo abre al revés, intercambia los valores de cerrado y abierto.
#define SERVO_CLOSED_ANGLE      (-45)
#define SERVO_OPEN_ANGLE        (45)

typedef struct {
    gpio_num_t gpio;
    int closed_angle;
    int open_angle;
    mcpwm_oper_handle_t operator;
    mcpwm_cmpr_handle_t comparator;
    mcpwm_gen_handle_t generator;
} servo_channel_t;

static mcpwm_timer_handle_t s_timer = NULL;
static bool s_initialized = false;

// Correspondencia: compartimento 1 -> GPIO18, 2 -> GPIO19, 3 -> GPIO21.
// Cambia estos GPIO si tu cableado es diferente.
static servo_channel_t s_servos[SERVO_CONTROL_NUM_SERVOS] = {
    { .gpio = GPIO_NUM_18, .closed_angle = SERVO_CLOSED_ANGLE, .open_angle = SERVO_OPEN_ANGLE },
    { .gpio = GPIO_NUM_19, .closed_angle = SERVO_CLOSED_ANGLE, .open_angle = SERVO_OPEN_ANGLE },
    { .gpio = GPIO_NUM_21, .closed_angle = SERVO_CLOSED_ANGLE, .open_angle = SERVO_OPEN_ANGLE },
};

static uint32_t angle_to_ticks(int angle)
{
    // Convierte -90..90 grados a 500..2500 microsegundos.
    return (uint32_t)(SERVO_MIN_PULSE_US +
        ((angle + 90) * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180);
}

static esp_err_t move_servo(uint8_t compartment, int angle)
{
    if (compartment < 1 || compartment > SERVO_CONTROL_NUM_SERVOS) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (angle < -90 || angle > 90) {
        return ESP_ERR_INVALID_ARG;
    }

    servo_channel_t *servo = &s_servos[compartment - 1];
    return mcpwm_comparator_set_compare_value(servo->comparator, angle_to_ticks(angle));
}

esp_err_t servo_control_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    esp_err_t err;
    mcpwm_timer_config_t timer_config = {
        .group_id = SERVO_MCPWM_GROUP,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = SERVO_TIMEBASE_HZ,
        .period_ticks = SERVO_PERIOD_TICKS,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    err = mcpwm_new_timer(&timer_config, &s_timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo crear el timer MCPWM: %s", esp_err_to_name(err));
        return err;
    }

    for (int i = 0; i < SERVO_CONTROL_NUM_SERVOS; i++) {
        servo_channel_t *servo = &s_servos[i];

        mcpwm_operator_config_t operator_config = {
            .group_id = SERVO_MCPWM_GROUP,
        };
        err = mcpwm_new_operator(&operator_config, &servo->operator);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo crear el operador del servo %d: %s", i + 1, esp_err_to_name(err));
            return err;
        }

        err = mcpwm_operator_connect_timer(servo->operator, s_timer);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo conectar el timer del servo %d: %s", i + 1, esp_err_to_name(err));
            return err;
        }

        mcpwm_comparator_config_t comparator_config = {
            .flags.update_cmp_on_tez = true,
        };
        err = mcpwm_new_comparator(servo->operator, &comparator_config, &servo->comparator);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo crear el comparador del servo %d: %s", i + 1, esp_err_to_name(err));
            return err;
        }

        // Arranca en la posición de cerrado.
        err = mcpwm_comparator_set_compare_value(
            servo->comparator,
            angle_to_ticks(servo->closed_angle)
        );
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo fijar la posición inicial del servo %d: %s", i + 1, esp_err_to_name(err));
            return err;
        }

        mcpwm_generator_config_t generator_config = {
            .gen_gpio_num = servo->gpio,
        };
        err = mcpwm_new_generator(servo->operator, &generator_config, &servo->generator);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo crear el generador del servo %d: %s", i + 1, esp_err_to_name(err));
            return err;
        }

        err = mcpwm_generator_set_action_on_timer_event(
            servo->generator,
            MCPWM_GEN_TIMER_EVENT_ACTION(
                MCPWM_TIMER_DIRECTION_UP,
                MCPWM_TIMER_EVENT_EMPTY,
                MCPWM_GEN_ACTION_HIGH
            )
        );
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo configurar el inicio del pulso del servo %d: %s", i + 1, esp_err_to_name(err));
            return err;
        }

        err = mcpwm_generator_set_action_on_compare_event(
            servo->generator,
            MCPWM_GEN_COMPARE_EVENT_ACTION(
                MCPWM_TIMER_DIRECTION_UP,
                servo->comparator,
                MCPWM_GEN_ACTION_LOW
            )
        );
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "No se pudo configurar el final del pulso del servo %d: %s", i + 1, esp_err_to_name(err));
            return err;
        }

        ESP_LOGI(TAG, "Servo %d configurado en GPIO %d", i + 1, servo->gpio);
    }

    err = mcpwm_timer_enable(s_timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo habilitar el timer MCPWM: %s", esp_err_to_name(err));
        return err;
    }

    err = mcpwm_timer_start_stop(s_timer, MCPWM_TIMER_START_NO_STOP);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo arrancar el timer MCPWM: %s", esp_err_to_name(err));
        return err;
    }

    s_initialized = true;
    ESP_LOGI(TAG, "Control de %d servos inicializado", SERVO_CONTROL_NUM_SERVOS);
    return ESP_OK;
}

esp_err_t servo_control_open(uint8_t compartment)
{
    if (compartment < 1 || compartment > SERVO_CONTROL_NUM_SERVOS) {
        return ESP_ERR_INVALID_ARG;
    }
    ESP_LOGI(TAG, "Abriendo compuerta %u", compartment);
    return move_servo(compartment, s_servos[compartment - 1].open_angle);
}

esp_err_t servo_control_close(uint8_t compartment)
{
    if (compartment < 1 || compartment > SERVO_CONTROL_NUM_SERVOS) {
        return ESP_ERR_INVALID_ARG;
    }
    ESP_LOGI(TAG, "Cerrando compuerta %u", compartment);
    return move_servo(compartment, s_servos[compartment - 1].closed_angle);
}
