#include "espnow_link.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "MEDICBOT_ESPNOW";

#define RX_QUEUE_LENGTH 10
#define ESPNOW_MAX_PAYLOAD 250
#define BROADCAST_MAC {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}

typedef struct {
    uint8_t source_mac[6];
    int data_len;
    uint8_t data[ESPNOW_MAX_PAYLOAD];
} rx_item_t;

static QueueHandle_t s_rx_queue;
static SemaphoreHandle_t s_peer_mutex;
static uint8_t s_peer_mac[6];
static bool s_peer_ready = false;
static uint16_t s_sequence = 0;
static medicbot_rx_handler_t s_rx_handler = NULL;

static const uint8_t s_broadcast_mac[6] = BROADCAST_MAC;

static void print_mac(const char *label, const uint8_t mac[6])
{
    ESP_LOGI(TAG, "%s %02X:%02X:%02X:%02X:%02X:%02X",
             label, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

const char *medicbot_msg_name(uint8_t type)
{
    switch (type) {
    case MSG_HELLO: return "HELLO";
    case MSG_HELLO_ACK: return "HELLO_ACK";
    case MSG_PING: return "PING";
    case MSG_PONG: return "PONG";
    case MSG_STATUS: return "STATUS";
    case MSG_DISPENSE_REQ: return "DISPENSE_REQ";
    case MSG_ACK: return "ACK";
    case MSG_DOOR_OPEN: return "DOOR_OPEN";
    case MSG_PICKUP_OK: return "PICKUP_OK";
    case MSG_CLOSE_DONE: return "CLOSE_DONE";
    case MSG_PICKUP_TIMEOUT: return "PICKUP_TIMEOUT";
    case MSG_ERROR: return "ERROR";
    default: return "UNKNOWN";
    }
}

static bool peer_is_known(void)
{
    bool ready;
    xSemaphoreTake(s_peer_mutex, portMAX_DELAY);
    ready = s_peer_ready;
    xSemaphoreGive(s_peer_mutex);
    return ready;
}

bool medicbot_espnow_peer_ready(void)
{
    return peer_is_known();
}

esp_err_t medicbot_espnow_get_peer_mac(uint8_t mac_out[6])
{
    if (mac_out == NULL) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s_peer_mutex, portMAX_DELAY);
    if (!s_peer_ready) {
        xSemaphoreGive(s_peer_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    memcpy(mac_out, s_peer_mac, 6);
    xSemaphoreGive(s_peer_mutex);
    return ESP_OK;
}

static esp_err_t add_peer_if_needed(const uint8_t mac[6])
{
    if (esp_now_is_peer_exist(mac)) return ESP_OK;

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = MEDICBOT_ESPNOW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;

    esp_err_t err = esp_now_add_peer(&peer);
    if (err == ESP_ERR_ESPNOW_EXIST) return ESP_OK;
    return err;
}

static void learn_peer(const uint8_t mac[6])
{
    if (mac == NULL || memcmp(mac, s_broadcast_mac, 6) == 0) return;

    esp_err_t err = add_peer_if_needed(mac);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudo registrar peer: %s", esp_err_to_name(err));
        return;
    }

    xSemaphoreTake(s_peer_mutex, portMAX_DELAY);
    memcpy(s_peer_mac, mac, 6);
    s_peer_ready = true;
    xSemaphoreGive(s_peer_mutex);
    print_mac("Peer aprendido:", mac);
}

static esp_err_t send_to_mac(const uint8_t mac[6], medicbot_msg_type_t type,
                             uint8_t compartment, int16_t value)
{
    medicbot_message_t msg = {
        .magic = MEDICBOT_MAGIC,
        .version = MEDICBOT_PROTOCOL_VERSION,
        .type = (uint8_t)type,
        .sequence = ++s_sequence,
        .compartment = compartment,
        .value = value,
    };

    esp_err_t err = esp_now_send(mac, (const uint8_t *)&msg, sizeof(msg));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error enviando %s: %s", medicbot_msg_name(type), esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "TX %-16s seq=%u compartimento=%u valor=%d",
                 medicbot_msg_name(type), msg.sequence, compartment, value);
    }
    return err;
}

esp_err_t medicbot_espnow_broadcast(medicbot_msg_type_t type,
                                    uint8_t compartment,
                                    int16_t value)
{
    return send_to_mac(s_broadcast_mac, type, compartment, value);
}

esp_err_t medicbot_espnow_send(medicbot_msg_type_t type,
                               uint8_t compartment,
                               int16_t value)
{
    uint8_t destination[6];
    esp_err_t err = medicbot_espnow_get_peer_mac(destination);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Todavia no se conoce la MAC del otro ESP32; no se envia %s",
                 medicbot_msg_name(type));
        return err;
    }
    return send_to_mac(destination, type, compartment, value);
}

static void recv_callback(const esp_now_recv_info_t *info,
                          const uint8_t *data, int data_len)
{
    if (info == NULL || info->src_addr == NULL || data == NULL ||
        data_len != sizeof(medicbot_message_t) || data_len > ESPNOW_MAX_PAYLOAD) {
        return;
    }

    rx_item_t item = {0};
    memcpy(item.source_mac, info->src_addr, 6);
    item.data_len = data_len;
    memcpy(item.data, data, data_len);

    // La callback corre en la tarea Wi-Fi: copiar a una cola y salir rapido.
    if (s_rx_queue != NULL) {
        (void)xQueueSend(s_rx_queue, &item, 0);
    }
}

static void send_callback(const esp_now_send_info_t *tx_info,
                          esp_now_send_status_t status)
{
    (void)tx_info;
    ESP_LOGD(TAG, "Resultado MAC de envio: %s",
             status == ESP_NOW_SEND_SUCCESS ? "OK" : "FALLO");
}

static void rx_worker_task(void *arg)
{
    (void)arg;
    rx_item_t item;

    while (1) {
        if (xQueueReceive(s_rx_queue, &item, portMAX_DELAY) != pdTRUE) continue;

        if (item.data_len != sizeof(medicbot_message_t)) continue;
        medicbot_message_t msg;
        memcpy(&msg, item.data, sizeof(msg));

        if (msg.magic != MEDICBOT_MAGIC || msg.version != MEDICBOT_PROTOCOL_VERSION) {
            ESP_LOGW(TAG, "Paquete descartado: magic/version incorrectos");
            continue;
        }

        learn_peer(item.source_mac);
        ESP_LOGI(TAG, "RX %-16s seq=%u compartimento=%u valor=%d",
                 medicbot_msg_name(msg.type), msg.sequence, msg.compartment, msg.value);

        // Handshake automatico: cualquiera puede iniciar el descubrimiento.
        if (msg.type == MSG_HELLO) {
            (void)send_to_mac(item.source_mac, MSG_HELLO_ACK, 0, 0);
        }

        if (s_rx_handler != NULL) {
            s_rx_handler(&msg, item.source_mac);
        }
    }
}

esp_err_t medicbot_espnow_init(medicbot_rx_handler_t handler)
{
    s_rx_handler = handler;
    s_rx_queue = xQueueCreate(RX_QUEUE_LENGTH, sizeof(rx_item_t));
    s_peer_mutex = xSemaphoreCreateMutex();
    if (s_rx_queue == NULL || s_peer_mutex == NULL) return ESP_ERR_NO_MEM;

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(MEDICBOT_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));

    uint8_t local_mac[6];
    ESP_ERROR_CHECK(esp_read_mac(local_mac, ESP_MAC_WIFI_STA));
    print_mac("MAC local STA:", local_mac);

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(recv_callback));
    ESP_ERROR_CHECK(esp_now_register_send_cb(send_callback));

    // Peer broadcast para el primer HELLO; luego se aprende la MAC y se usa unicast.
    ESP_ERROR_CHECK(add_peer_if_needed(s_broadcast_mac));

    BaseType_t task_ok = xTaskCreate(rx_worker_task, "espnow_rx", 4096, NULL, 5, NULL);
    if (task_ok != pdPASS) return ESP_ERR_NO_MEM;

    ESP_LOGI(TAG, "ESP-NOW listo. Canal fijo: %d", MEDICBOT_ESPNOW_CHANNEL);
    return ESP_OK;
}
