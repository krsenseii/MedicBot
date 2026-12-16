#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#define MAXIMUM_RETRY        5
#define WIFI_CONNECTED_BIT   BIT0
#define WIFI_FAIL_BIT        BIT1
#define WIFI_NVS_NAMESPACE   "wifi_cfg"
#define WIFI_DEFAULT_SSID    "TU_SSID"
#define WIFI_DEFAULT_PASS    "TU_PASSWORD"

static const char *TAG = "WIFI_STA";
static EventGroupHandle_t s_wifi_event_group;
static int s_retry_num = 0;

static void get_saved_credentials(char *ssid, size_t ssid_len, char *pass, size_t pass_len)
{
    strlcpy(ssid, WIFI_DEFAULT_SSID, ssid_len);
    strlcpy(pass, WIFI_DEFAULT_PASS, pass_len);

    nvs_handle_t nvs_handle;
    if (nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &nvs_handle) == ESP_OK) {
        size_t required_ssid = ssid_len;
        if (nvs_get_str(nvs_handle, "ssid", ssid, &required_ssid) != ESP_OK) {
            strlcpy(ssid, WIFI_DEFAULT_SSID, ssid_len);
        }

        size_t required_pass = pass_len;
        if (nvs_get_str(nvs_handle, "pass", pass, &required_pass) != ESP_OK) {
            strlcpy(pass, WIFI_DEFAULT_PASS, pass_len);
        }

        nvs_close(nvs_handle);
    }
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < MAXIMUM_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGW(TAG, "Reintentando conexion (%d/%d)...", s_retry_num, MAXIMUM_RETRY);
        } else {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "IP obtenida: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

void wifi_init_sta(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    char target_ssid[32] = {0};
    char target_pass[64] = {0};
    get_saved_credentials(target_ssid, sizeof(target_ssid), target_pass, sizeof(target_pass));

    wifi_config_t wifi_sta_config = {0};
    strlcpy((char *)wifi_sta_config.sta.ssid, target_ssid, sizeof(wifi_sta_config.sta.ssid));
    strlcpy((char *)wifi_sta_config.sta.password, target_pass, sizeof(wifi_sta_config.sta.password));
    wifi_sta_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    ESP_LOGI(TAG, "Intentando conexion a: %s...", target_ssid);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_sta_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE,
        pdFALSE,
        portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT) {
        ESP_LOGI(TAG, "Wi-Fi listo");
    } else if (bits & WIFI_FAIL_BIT) {
        ESP_LOGW(TAG, "No se pudo conectar a %s tras %d reintentos", target_ssid, MAXIMUM_RETRY);
    }
}