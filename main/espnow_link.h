#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define MEDICBOT_ESPNOW_CHANNEL 1
#define MEDICBOT_MAGIC 0x4D42u
#define MEDICBOT_PROTOCOL_VERSION 1u

typedef enum {
    MSG_HELLO = 1,
    MSG_HELLO_ACK,
    MSG_PING,
    MSG_PONG,
    MSG_STATUS,
    MSG_DISPENSE_REQ,
    MSG_ACK,
    MSG_DOOR_OPEN,
    MSG_PICKUP_OK,
    MSG_CLOSE_DONE,
    MSG_PICKUP_TIMEOUT,
    MSG_ERROR
} medicbot_msg_type_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t version;
    uint8_t type;
    uint16_t sequence;
    uint8_t compartment;
    int16_t value;
} medicbot_message_t;

typedef void (*medicbot_rx_handler_t)(const medicbot_message_t *message,
                                      const uint8_t source_mac[6]);

/** Inicializa Wi-Fi STA + ESP-NOW, fija el canal y registra recepción. */
esp_err_t medicbot_espnow_init(medicbot_rx_handler_t handler);

/** Envía al peer aprendido durante el handshake. Devuelve error si aún no hay peer. */
esp_err_t medicbot_espnow_send(medicbot_msg_type_t type,
                               uint8_t compartment,
                               int16_t value);

/** Envia por broadcast; se usa para descubrir la otra placa al arrancar. */
esp_err_t medicbot_espnow_broadcast(medicbot_msg_type_t type,
                                    uint8_t compartment,
                                    int16_t value);

/** True cuando ya se ha aprendido la MAC de la otra placa. */
bool medicbot_espnow_peer_ready(void);

/** Copia la MAC remota aprendida (6 bytes). */
esp_err_t medicbot_espnow_get_peer_mac(uint8_t mac_out[6]);

const char *medicbot_msg_name(uint8_t type);
