#include <inttypes.h>
#include <stdbool.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "espnow_link.h"
#include "servo_control.h"

static const char *TAG = "MEDICBOT_APP";

// CAMBIAR EN CADA PLACA:
// ESP32 del robot:      APP_ROLE_ROBOT
// ESP32 de estanteria:  APP_ROLE_SHELF
#define APP_ROLE_ROBOT 1
#define APP_ROLE_SHELF 2
#define APP_ROLE APP_ROLE_ROBOT

// Prueba inicial: al arrancar, el robot solicita una vez el compartimento 1.
// Ponlo a 0 cuando quieras que la solicitud salga desde la logica real del robot.
#define SEND_TEST_REQUEST_ON_BOOT 1
#define TEST_COMPARTMENT 1

// La estanteria cerrara la compuerta si el robot no confirma la recogida.
#define DOOR_TIMEOUT_MS 10000

#if APP_ROLE == APP_ROLE_SHELF
static SemaphoreHandle_t s_door_mutex = NULL;
static uint8_t s_open_compartment = 0; // 0 = ninguna compuerta abierta
static int64_t s_door_deadline_us = 0;

static void handle_dispense_request(const medicbot_message_t *msg)
{
    const uint8_t compartment = msg->compartment;

    if (compartment < 1 || compartment > SERVO_CONTROL_NUM_SERVOS) {
        ESP_LOGW(TAG, "Compartimento no valido: %u", compartment);
        (void)medicbot_espnow_send(MSG_ERROR, compartment, -1);
        return;
    }

    bool already_open = false;
    bool busy = false;
    esp_err_t err = ESP_OK;

    xSemaphoreTake(s_door_mutex, portMAX_DELAY);

    if (s_open_compartment != 0) {
        if (s_open_compartment == compartment) {
            // Mensaje repetido: no volver a accionar ni ampliar el timeout.
            already_open = true;
        } else {
            busy = true;
        }
    } else {
        err = servo_control_open(compartment);
        if (err == ESP_OK) {
            s_open_compartment = compartment;
            s_door_deadline_us = esp_timer_get_time() + ((int64_t)DOOR_TIMEOUT_MS * 1000);
        }
    }

    xSemaphoreGive(s_door_mutex);

    if (busy) {
        ESP_LOGW(TAG, "Estanteria ocupada: ya hay una compuerta abierta");
        (void)medicbot_espnow_send(MSG_ERROR, compartment, -2);
        return;
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo abrir el servo del compartimento %u: %s",
                 compartment, esp_err_to_name(err));
        (void)medicbot_espnow_send(MSG_ERROR, compartment, (int16_t)err);
        return;
    }

    if (already_open) {
        ESP_LOGW(TAG, "Solicitud duplicada para el compartimento %u; sigue abierto", compartment);
    } else {
        ESP_LOGI(TAG, "Compuerta del compartimento %u abierta", compartment);
    }

    (void)medicbot_espnow_send(MSG_ACK, compartment, 0);
    (void)medicbot_espnow_send(MSG_DOOR_OPEN, compartment, 0);
}

static void handle_pickup_ok(const medicbot_message_t *msg)
{
    const uint8_t compartment = msg->compartment;
    esp_err_t err = ESP_OK;
    bool matched = false;

    xSemaphoreTake(s_door_mutex, portMAX_DELAY);

    if (s_open_compartment == compartment && compartment != 0) {
        matched = true;
        err = servo_control_close(compartment);
        if (err == ESP_OK) {
            s_open_compartment = 0;
            s_door_deadline_us = 0;
        }
    }

    xSemaphoreGive(s_door_mutex);

    if (!matched) {
        ESP_LOGW(TAG, "PICKUP_OK ignorado: el compartimento %u no esta abierto", compartment);
        return;
    }

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Recogida confirmada; compuerta %u cerrada", compartment);
        (void)medicbot_espnow_send(MSG_CLOSE_DONE, compartment, 0);
    } else {
        ESP_LOGE(TAG, "Fallo al cerrar el compartimento %u: %s", compartment, esp_err_to_name(err));
        (void)medicbot_espnow_send(MSG_ERROR, compartment, (int16_t)err);
    }
}

static void shelf_safety_task(void *arg)
{
    (void)arg;

    while (1) {
        uint8_t compartment_to_close = 0;
        esp_err_t err = ESP_OK;
        const int64_t now_us = esp_timer_get_time();

        xSemaphoreTake(s_door_mutex, portMAX_DELAY);
        if (s_open_compartment != 0 && now_us >= s_door_deadline_us) {
            compartment_to_close = s_open_compartment;
            err = servo_control_close(compartment_to_close);
            if (err == ESP_OK) {
                s_open_compartment = 0;
                s_door_deadline_us = 0;
            } else {
                // Reintentar el cierre un segundo despues si falla el movimiento.
                s_door_deadline_us = now_us + 1000000;
            }
        }
        xSemaphoreGive(s_door_mutex);

        if (compartment_to_close != 0) {
            if (err == ESP_OK) {
                ESP_LOGW(TAG, "Timeout: cerrada compuerta %u por seguridad", compartment_to_close);
                (void)medicbot_espnow_send(MSG_PICKUP_TIMEOUT, compartment_to_close, 0);
            } else {
                ESP_LOGE(TAG, "Fallo al cerrar por timeout la compuerta %u: %s",
                         compartment_to_close, esp_err_to_name(err));
                (void)medicbot_espnow_send(MSG_ERROR, compartment_to_close, (int16_t)err);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
#endif

static void on_message(const medicbot_message_t *msg, const uint8_t source_mac[6])
{
    (void)source_mac;

#if APP_ROLE == APP_ROLE_SHELF
    if (msg->type == MSG_PING) {
        (void)medicbot_espnow_send(MSG_PONG, 0, 0);
    } else if (msg->type == MSG_DISPENSE_REQ) {
        ESP_LOGI(TAG, "DISPENSE_REQ recibido para compartimento %u", msg->compartment);
        handle_dispense_request(msg);
    } else if (msg->type == MSG_PICKUP_OK) {
        ESP_LOGI(TAG, "PICKUP_OK recibido para compartimento %u", msg->compartment);
        handle_pickup_ok(msg);
    }
#else
    if (msg->type == MSG_PONG) {
        ESP_LOGI(TAG, "PONG recibido: enlace bidireccional operativo");
    } else if (msg->type == MSG_ACK) {
        ESP_LOGI(TAG, "La estanteria ha aceptado la solicitud del compartimento %u", msg->compartment);
    } else if (msg->type == MSG_DOOR_OPEN) {
        ESP_LOGI(TAG, "La estanteria confirma apertura del compartimento %u", msg->compartment);
    } else if (msg->type == MSG_CLOSE_DONE) {
        ESP_LOGI(TAG, "La estanteria confirma cierre del compartimento %u", msg->compartment);
    } else if (msg->type == MSG_PICKUP_TIMEOUT || msg->type == MSG_ERROR) {
        ESP_LOGW(TAG, "La estanteria informa de timeout/error (compartimento %u, valor=%d)",
                 msg->compartment, msg->value);
    }
#endif
}

void app_main(void)
{
#if APP_ROLE == APP_ROLE_SHELF
    s_door_mutex = xSemaphoreCreateMutex();
    if (s_door_mutex == NULL) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    // Los servos se inicializan solo en el ESP32 de la estanteria.
    ESP_ERROR_CHECK(servo_control_init());
#endif

    ESP_ERROR_CHECK(medicbot_espnow_init(on_message));

#if APP_ROLE == APP_ROLE_ROBOT
    ESP_LOGI(TAG, "ROL: ROBOT. Buscando estanteria...");
    while (!medicbot_espnow_peer_ready()) {
        (void)medicbot_espnow_broadcast(MSG_HELLO, 0, 0);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

#if SEND_TEST_REQUEST_ON_BOOT
    ESP_LOGI(TAG, "Prueba: solicitando apertura del compartimento %d", TEST_COMPARTMENT);
    (void)medicbot_espnow_send(MSG_DISPENSE_REQ, TEST_COMPARTMENT, 0);
#endif

    while (1) {
        (void)medicbot_espnow_send(MSG_PING, 0, 0);
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
#else
    ESP_LOGI(TAG, "ROL: ESTANTERIA. Esperando al robot...");

    BaseType_t task_ok = xTaskCreate(shelf_safety_task, "shelf_safety", 3072, NULL, 5, NULL);
    if (task_ok != pdPASS) {
        ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
    }

    while (!medicbot_espnow_peer_ready()) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    while (1) {
        (void)medicbot_espnow_send(MSG_STATUS, 0, 1);
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
#endif
}
