#ifndef MEDICBOT_ESPNOW_H
#define MEDICBOT_ESPNOW_H

#include <stdint.h>
#include "esp_err.h"

typedef enum {
    OPEN_REQUEST = 1,
    CLOSE_REQUEST,
    OPEN_DONE,
    CLOSE_DONE,
    ERROR
} medicbot_msg_type_t;

typedef enum {
    STATUS_OK = 0,
    STATUS_BUSY,
    STATUS_FAILED
} medicbot_status_t;

typedef struct {
    medicbot_msg_type_t type;
    uint8_t shelf_id;
    uint16_t sequence;
    medicbot_status_t status;
} medicbot_event_t;

typedef void (*medicbot_event_cb_t)(
    const medicbot_event_t *event
);

// Inicializar comunicación con el otro ESP32
esp_err_t medicbot_espnow_init(
    const uint8_t peer_mac[6],
    uint8_t channel,
    medicbot_event_cb_t callback
);

// Enviar solicitud de apertura
esp_err_t medicbot_espnow_open(uint8_t shelf_id);

// Enviar solicitud de cierre
esp_err_t medicbot_espnow_close(uint8_t shelf_id);

// Responder a una solicitud recibida
esp_err_t medicbot_espnow_reply(
    const medicbot_event_t *request,
    medicbot_msg_type_t response,
    medicbot_status_t status
);

#endif