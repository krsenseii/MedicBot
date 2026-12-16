#include "mqtt_client.h"
#include "iot_controller.h"
#include "esp_log.h"

// ========================================
// CONFIGURACION DE THINGSBOARD
// ========================================

#define THINGSBOARD_URI "mqtt://eu.thingsboard.cloud"
#define THINGSBOARD_ACCESS_TOKEN "jr3zgy5oyg9ljbsuse6y" 

static const char *TAG = "IOT_CONTROLLER";
static esp_mqtt_client_handle_t mqtt_client = NULL;

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    esp_mqtt_event_handle_t event = event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            ESP_LOGI(TAG, "¡MQTT CONECTADO A THINGSBOARD EXITO!");
            break;
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "MQTT DESCONECTADO (Posible token incorrecto o sin internet)");
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGE(TAG, "MQTT ERROR de conexión");
            break;
        default:
            break;
    }
}

static void mqtt_app_start(void)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = THINGSBOARD_URI,
        .credentials.username = THINGSBOARD_ACCESS_TOKEN,
    };

    mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    // Registramos el chivato para ver los eventos en consola
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(mqtt_client);
    ESP_LOGI(TAG, "Cliente MQTT iniciado hacia ThingsBoard Cloud");
}