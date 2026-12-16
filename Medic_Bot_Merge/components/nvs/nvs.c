// ===============================
// Bibliotecas privadas
// ===============================

#include "nvs.h"

// ===============================
// Bibliotecas publicas
// ===============================

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"

// ===============================
// Definiciones de constantes
// ===============================

#define DEFAULT_STA_SSID "MedicBot"
#define DEFAULT_STA_PASS "MedicBot123"

static const char *TAG = "NVS_CREDENTIALS";

// ===============================
// Funciones de NVS
// ===============================

void get_saved_credentials(char *ssid, char *pass)
{
    // Solo lectura de NVS
    nvs_handle_t my_handle;
    esp_err_t err = nvs_open("wifi_store", NVS_READONLY, &my_handle);
    if (err == ESP_OK) {
        size_t ssid_len = 32;
        size_t pass_len = 64;
        nvs_get_str(my_handle, "ssid", ssid, &ssid_len);
        nvs_get_str(my_handle, "pass", pass, &pass_len);
        nvs_close(my_handle);
        ESP_LOGI(TAG, "Credenciales leídas de NVS -> SSID: %s", ssid);
    } else {
        // Establecer wifi por defecto si no hay credenciales guardadas
        strcpy(ssid, DEFAULT_STA_SSID);
        strcpy(pass, DEFAULT_STA_PASS);
        ESP_LOGI(TAG, "NVS vacía. Usando credenciales por defecto -> SSID: %s", ssid);
    }
}
/*
void save_credentials(const char *ssid, const char *pass)
{
    // Solo escritura de NVS
    nvs_handle_t my_handle;
    if (nvs_open("wifi_store", NVS_READWRITE, &my_handle) == ESP_OK) {
        nvs_set_str(my_handle, "ssid", ssid);
        nvs_set_str(my_handle, "pass", pass);
        nvs_commit(my_handle);
        nvs_close(my_handle);
        ESP_LOGI(TAG, "Nuevas credenciales guardadas en NVS");
    }
}
*/

