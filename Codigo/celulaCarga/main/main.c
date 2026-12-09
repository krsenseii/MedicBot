
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"

#include "esp_adc/adc_oneshot.h"

#define ADC_CHANNEL ADC_CHANNEL_6

static const char *TAG = "GPIO34_TEST";

void app_main(void)
{
    adc_oneshot_unit_handle_t adc_handle;

    // Configuracion de ADC1
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(
            &unit_config,
            &adc_handle
        )
    );

    // Configuracion del canal GPIO34
    adc_oneshot_chan_cfg_t channel_config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten = ADC_ATTEN_DB_12
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            adc_handle,
            ADC_CHANNEL,
            &channel_config
        )
    );

    ESP_LOGI(TAG, "ADC GPIO34 iniciado correctamente");

    // Lectura continua
    while (1)
    {
        int raw = 0;

        esp_err_t result = adc_oneshot_read(
            adc_handle,
            ADC_CHANNEL,
            &raw
        );

        if (result == ESP_OK)
        {
            ESP_LOGI(
                TAG,
                "GPIO34 RAW = %d",
                raw
            );
        }
        else
        {
            ESP_LOGE(
                TAG,
                "Error ADC: %s",
                esp_err_to_name(result)
            );
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
