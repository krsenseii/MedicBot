/*
 * medicbot_espnow.c
 * ESP-NOW transport layer for MedicBot.
 * Target: ESP-IDF 5.5.5
 *
 * This implementation expects the public header previously defined:
 *   medicbot_espnow.h
 *
 * Wi-Fi must already be initialized, configured in STA mode (or AP+STA),
 * and started by the application's wifi_manager before calling
 * medicbot_espnow_init().
 */

#include "medicbot_espnow.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_wifi.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

// -----------------------------------------------------------------------------
// Configuration
// -----------------------------------------------------------------------------

#define MEDICBOT_ESPNOW_RX_QUEUE_LENGTH      10
#define MEDICBOT_ESPNOW_TX_QUEUE_LENGTH      10
#define MEDICBOT_ESPNOW_TASK_STACK_SIZE      3072
#define MEDICBOT_ESPNOW_TASK_PRIORITY        4

#define MEDICBOT_ESPNOW_MAGIC                0x4D42U  // ASCII: "MB"
#define MEDICBOT_ESPNOW_PROTOCOL_VERSION     1U

static const char *TAG = "MEDICBOT_ESPNOW";

// -----------------------------------------------------------------------------
// Private wire format
// -----------------------------------------------------------------------------
// Do not transmit medicbot_event_t directly: enum sizes and structure padding
// are compiler-dependent. Both ESP32s must use this same packet format.

_Static_assert(sizeof(uint16_t) == 2, "Unexpected uint16_t size");

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t  version;
    uint8_t  type;
    uint8_t  shelf_id;
    uint16_t sequence;
    uint8_t  status;
} medicbot_packet_t;

_Static_assert(sizeof(medicbot_packet_t) <= ESP_NOW_MAX_DATA_LEN,
               "MedicBot ESP-NOW packet exceeds ESP-NOW v1 payload limit");

// -----------------------------------------------------------------------------
// Private state
// -----------------------------------------------------------------------------

static uint8_t s_peer_mac[ESP_NOW_ETH_ALEN];
static uint8_t s_peer_channel;

static QueueHandle_t s_rx_queue = NULL;
static QueueHandle_t s_tx_queue = NULL;
static SemaphoreHandle_t s_tx_done_semaphore = NULL;

static TaskHandle_t s_rx_task_handle = NULL;
static TaskHandle_t s_tx_task_handle = NULL;

static medicbot_event_cb_t s_event_callback = NULL;
static bool s_initialized = false;

static uint16_t s_sequence_counter = 0;
static portMUX_TYPE s_sequence_mux = portMUX_INITIALIZER_UNLOCKED;

// -----------------------------------------------------------------------------
// Validation helpers
// -----------------------------------------------------------------------------

static bool is_valid_peer_mac(const uint8_t mac[ESP_NOW_ETH_ALEN])
{
    if (mac == NULL) {
        return false;
    }

    bool all_zero = true;

    for (size_t i = 0; i < ESP_NOW_ETH_ALEN; ++i) {
        if (mac[i] != 0x00U) {
            all_zero = false;
            break;
        }
    }

    // ESP-NOW peer in this module must be a unicast MAC address.
    return (!all_zero && ((mac[0] & 0x01U) == 0U));
}

static bool is_valid_message_type(uint8_t type)
{
    return (type >= (uint8_t)OPEN_REQUEST &&
            type <= (uint8_t)ERROR);
}

static bool is_valid_status(uint8_t status)
{
    return (status <= (uint8_t)STATUS_FAILED);
}

static uint16_t get_next_sequence(void)
{
    uint16_t sequence;

    portENTER_CRITICAL(&s_sequence_mux);
    ++s_sequence_counter;
    if (s_sequence_counter == 0U) {
        ++s_sequence_counter;  // Keep zero available as an invalid/unset value.
    }
    sequence = s_sequence_counter;
    portEXIT_CRITICAL(&s_sequence_mux);

    return sequence;
}

// -----------------------------------------------------------------------------
// Internal transmit helper
// -----------------------------------------------------------------------------
// Public API functions enqueue packets. A dedicated task serializes calls to
// esp_now_send(), waiting for the send callback before sending the next packet.

static esp_err_t enqueue_packet(const medicbot_packet_t *packet)
{
    if (!s_initialized || s_tx_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    if (packet == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (xQueueSend(s_tx_queue, packet, 0) != pdTRUE) {
        ESP_LOGW(TAG, "TX queue full; packet was not queued");
        return ESP_ERR_TIMEOUT;
    }

    // ESP_OK means queued for transmission, not yet delivered to the peer.
    return ESP_OK;
}

static medicbot_packet_t make_packet(medicbot_msg_type_t type,
                                     uint8_t shelf_id,
                                     uint16_t sequence,
                                     medicbot_status_t status)
{
    medicbot_packet_t packet = {
        .magic = MEDICBOT_ESPNOW_MAGIC,
        .version = MEDICBOT_ESPNOW_PROTOCOL_VERSION,
        .type = (uint8_t)type,
        .shelf_id = shelf_id,
        .sequence = sequence,
        .status = (uint8_t)status
    };

    return packet;
}

// -----------------------------------------------------------------------------
// ESP-NOW receive callback (Wi-Fi task context)
// -----------------------------------------------------------------------------

static void medicbot_recv_cb(const esp_now_recv_info_t *recv_info,
                             const uint8_t *data,
                             int data_len)
{
    medicbot_packet_t packet;
    medicbot_event_t event;

    if (recv_info == NULL || recv_info->src_addr == NULL || data == NULL) {
        ESP_LOGW(TAG, "Received packet with null pointer");
        return;
    }

    // This module is configured for one remote peer.
    if (memcmp(recv_info->src_addr, s_peer_mac, ESP_NOW_ETH_ALEN) != 0) {
        ESP_LOGW(TAG, "Packet received from an unknown MAC");
        return;
    }

    if (data_len != (int)sizeof(medicbot_packet_t)) {
        ESP_LOGW(TAG, "Invalid packet length: %d", data_len);
        return;
    }

    memcpy(&packet, data, sizeof(packet));

    if (packet.magic != MEDICBOT_ESPNOW_MAGIC) {
        ESP_LOGW(TAG, "Invalid packet magic");
        return;
    }

    if (packet.version != MEDICBOT_ESPNOW_PROTOCOL_VERSION) {
        ESP_LOGW(TAG, "Unsupported protocol version: %u",
                 (unsigned int)packet.version);
        return;
    }

    if (!is_valid_message_type(packet.type) ||
        !is_valid_status(packet.status)) {
        ESP_LOGW(TAG, "Invalid message type or status");
        return;
    }

    event.type = (medicbot_msg_type_t)packet.type;
    event.shelf_id = packet.shelf_id;
    event.sequence = packet.sequence;
    event.status = (medicbot_status_t)packet.status;

    // Keep this callback short: application code runs in the RX task below.
    if (s_rx_queue == NULL ||
        xQueueSend(s_rx_queue, &event, 0) != pdTRUE) {
        ESP_LOGW(TAG, "RX queue full; received event discarded");
    }
}

// -----------------------------------------------------------------------------
// ESP-NOW send callback (Wi-Fi task context)
// -----------------------------------------------------------------------------

static void medicbot_send_cb(const esp_now_send_info_t *tx_info,
                             esp_now_send_status_t status)
{
    (void)tx_info;

    if (status == ESP_NOW_SEND_SUCCESS) {
        ESP_LOGD(TAG, "ESP-NOW frame delivered at MAC layer");
    } else {
        ESP_LOGW(TAG, "ESP-NOW frame transmission failed at MAC layer");
    }

    // The TX task sends one frame at a time and waits for this notification.
    if (s_tx_done_semaphore != NULL) {
        (void)xSemaphoreGive(s_tx_done_semaphore);
    }
}

// -----------------------------------------------------------------------------
// RX event task
// -----------------------------------------------------------------------------

static void medicbot_rx_task(void *arg)
{
    medicbot_event_t event;
    (void)arg;

    for (;;) {
        if (xQueueReceive(s_rx_queue, &event, portMAX_DELAY) == pdTRUE) {
            if (s_event_callback != NULL) {
                // The event pointer is valid only for the duration of this call.
                s_event_callback(&event);
            }
        }
    }
}

// -----------------------------------------------------------------------------
// TX task
// -----------------------------------------------------------------------------

static void medicbot_tx_task(void *arg)
{
    medicbot_packet_t packet;
    (void)arg;

    for (;;) {
        if (xQueueReceive(s_tx_queue, &packet, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        esp_err_t ret = esp_now_send(s_peer_mac,
                                     (const uint8_t *)&packet,
                                     sizeof(packet));

        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_now_send() failed: %s", esp_err_to_name(ret));
            continue;
        }

        // Serialize transmissions. The send callback releases this semaphore.
        // ESP-NOW invokes the callback for both success and MAC-level failure.
        if (xSemaphoreTake(s_tx_done_semaphore, portMAX_DELAY) != pdTRUE) {
            ESP_LOGE(TAG, "Could not wait for ESP-NOW send completion");
        }
    }
}

// -----------------------------------------------------------------------------
// Initialization cleanup helper
// -----------------------------------------------------------------------------

static void cleanup_initialization(bool now_initialized,
                                   bool recv_callback_registered,
                                   bool send_callback_registered,
                                   bool peer_added)
{
    // Stop ESP-NOW callbacks before deleting queues/semaphores.
    if (now_initialized) {
        if (recv_callback_registered) {
            (void)esp_now_unregister_recv_cb();
        }

        if (send_callback_registered) {
            (void)esp_now_unregister_send_cb();
        }

        if (peer_added) {
            (void)esp_now_del_peer(s_peer_mac);
        }

        (void)esp_now_deinit();
    }

    if (s_rx_task_handle != NULL) {
        vTaskDelete(s_rx_task_handle);
        s_rx_task_handle = NULL;
    }

    if (s_tx_task_handle != NULL) {
        vTaskDelete(s_tx_task_handle);
        s_tx_task_handle = NULL;
    }

    if (s_rx_queue != NULL) {
        vQueueDelete(s_rx_queue);
        s_rx_queue = NULL;
    }

    if (s_tx_queue != NULL) {
        vQueueDelete(s_tx_queue);
        s_tx_queue = NULL;
    }

    if (s_tx_done_semaphore != NULL) {
        vSemaphoreDelete(s_tx_done_semaphore);
        s_tx_done_semaphore = NULL;
    }

    s_event_callback = NULL;
    s_initialized = false;
}

// -----------------------------------------------------------------------------
// Public API: initialization
// -----------------------------------------------------------------------------

esp_err_t medicbot_espnow_init(const uint8_t peer_mac[6],
                               uint8_t channel,
                               medicbot_event_cb_t callback)
{
    esp_err_t ret;
    bool now_initialized = false;
    bool recv_callback_registered = false;
    bool send_callback_registered = false;
    bool peer_added = false;

    if (s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (!is_valid_peer_mac(peer_mac) || callback == NULL || channel > 14U) {
        return ESP_ERR_INVALID_ARG;
    }

    memcpy(s_peer_mac, peer_mac, ESP_NOW_ETH_ALEN);
    s_peer_channel = channel;
    s_event_callback = callback;

    // Wi-Fi must already be initialized and started by wifi_manager.
    // This module does not initialize, connect, stop, or reconfigure Wi-Fi.
    wifi_mode_t wifi_mode;
    ret = esp_wifi_get_mode(&wifi_mode);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi is not initialized: %s", esp_err_to_name(ret));
        s_event_callback = NULL;
        return ret;
    }

    if (wifi_mode != WIFI_MODE_STA && wifi_mode != WIFI_MODE_APSTA) {
        ESP_LOGE(TAG, "Wi-Fi must be in STA or AP+STA mode");
        s_event_callback = NULL;
        return ESP_ERR_INVALID_STATE;
    }

    s_rx_queue = xQueueCreate(MEDICBOT_ESPNOW_RX_QUEUE_LENGTH,
                              sizeof(medicbot_event_t));
    s_tx_queue = xQueueCreate(MEDICBOT_ESPNOW_TX_QUEUE_LENGTH,
                              sizeof(medicbot_packet_t));
    s_tx_done_semaphore = xSemaphoreCreateBinary();

    if (s_rx_queue == NULL || s_tx_queue == NULL ||
        s_tx_done_semaphore == NULL) {
        ESP_LOGE(TAG, "Could not allocate ESP-NOW queues/semaphore");
        cleanup_initialization(false, false, false, false);
        return ESP_ERR_NO_MEM;
    }

    ret = esp_now_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_now_init() failed: %s", esp_err_to_name(ret));
        cleanup_initialization(false, false, false, false);
        return ret;
    }
    now_initialized = true;

    ret = esp_now_register_recv_cb(medicbot_recv_cb);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Register RX callback failed: %s", esp_err_to_name(ret));
        goto init_error;
    }
    recv_callback_registered = true;

    ret = esp_now_register_send_cb(medicbot_send_cb);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Register TX callback failed: %s", esp_err_to_name(ret));
        goto init_error;
    }
    send_callback_registered = true;

    // Add the remote ESP32 as a peer. channel == 0 means current Wi-Fi channel.
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, s_peer_mac, ESP_NOW_ETH_ALEN);
    peer.channel = s_peer_channel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;

    ret = esp_now_add_peer(&peer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_now_add_peer() failed: %s", esp_err_to_name(ret));
        goto init_error;
    }
    peer_added = true;

    // RX task dispatches received events to the application's callback.
    if (xTaskCreate(medicbot_rx_task,
                    "medicbot_espnow_rx",
                    MEDICBOT_ESPNOW_TASK_STACK_SIZE,
                    NULL,
                    MEDICBOT_ESPNOW_TASK_PRIORITY,
                    &s_rx_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "Could not create RX task");
        ret = ESP_ERR_NO_MEM;
        goto init_error;
    }

    // TX task serializes frames and waits for each MAC send callback.
    if (xTaskCreate(medicbot_tx_task,
                    "medicbot_espnow_tx",
                    MEDICBOT_ESPNOW_TASK_STACK_SIZE,
                    NULL,
                    MEDICBOT_ESPNOW_TASK_PRIORITY,
                    &s_tx_task_handle) != pdPASS) {
        ESP_LOGE(TAG, "Could not create TX task");
        ret = ESP_ERR_NO_MEM;
        goto init_error;
    }

    s_initialized = true;

    ESP_LOGI(TAG,
             "ESP-NOW ready. Peer: %02X:%02X:%02X:%02X:%02X:%02X, channel: %u",
             s_peer_mac[0], s_peer_mac[1], s_peer_mac[2],
             s_peer_mac[3], s_peer_mac[4], s_peer_mac[5],
             (unsigned int)s_peer_channel);

    return ESP_OK;

init_error:
    cleanup_initialization(now_initialized,
                           recv_callback_registered,
                           send_callback_registered,
                           peer_added);
    return ret;
}

// -----------------------------------------------------------------------------
// Public API: request shelf opening
// -----------------------------------------------------------------------------

esp_err_t medicbot_espnow_open(uint8_t shelf_id)
{
    medicbot_packet_t packet;

    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    packet = make_packet(OPEN_REQUEST,
                         shelf_id,
                         get_next_sequence(),
                         STATUS_OK);

    return enqueue_packet(&packet);
}

// -----------------------------------------------------------------------------
// Public API: request shelf closing
// -----------------------------------------------------------------------------

esp_err_t medicbot_espnow_close(uint8_t shelf_id)
{
    medicbot_packet_t packet;

    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    packet = make_packet(CLOSE_REQUEST,
                         shelf_id,
                         get_next_sequence(),
                         STATUS_OK);

    return enqueue_packet(&packet);
}

// -----------------------------------------------------------------------------
// Public API: reply to a received request
// -----------------------------------------------------------------------------

esp_err_t medicbot_espnow_reply(const medicbot_event_t *request,
                                medicbot_msg_type_t response,
                                medicbot_status_t status)
{
    medicbot_packet_t packet;

    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (request == NULL ||
        (int)status < (int)STATUS_OK ||
        (int)status > (int)STATUS_FAILED ||
        (response != OPEN_DONE &&
         response != CLOSE_DONE &&
         response != ERROR) ||
        (request->type != OPEN_REQUEST &&
         request->type != CLOSE_REQUEST)) {
        return ESP_ERR_INVALID_ARG;
    }

    // Prevent accidentally acknowledging an unrelated request.
    if ((response == OPEN_DONE && request->type != OPEN_REQUEST) ||
        (response == CLOSE_DONE && request->type != CLOSE_REQUEST)) {
        return ESP_ERR_INVALID_ARG;
    }

    // A reply reuses the sequence number of the request it acknowledges.
    packet = make_packet(response,
                         request->shelf_id,
                         request->sequence,
                         status);

    return enqueue_packet(&packet);
}