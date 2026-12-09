
#include "weight_sensor.h"

#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define ADC_CHANNEL ADC_CHANNEL_6
#define ADC_UNIT_USED ADC_UNIT_1

#define SAMPLE_COUNT 100

// Divisor de tension:
// Resistencia superior: 10k
// Resistencia inferior: 20k
#define DIVIDER_RATIO 1.5f

// Umbrales de deteccion
#define DETECT_G 5.0f
#define RELEASE_G 2.0f

static const char *TAG = "WEIGHT";

static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t cali_handle = NULL;

static bool adc_calibrated = false;

static float zero_voltage = 0.0f;
static float grams_per_volt = 0.0f;

static bool object_present = false;

/* =========================
   INICIALIZAR ADC
   ========================= */

void weight_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_USED,
        .ulp_mode = ADC_ULP_MODE_DISABLE
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(
            &unit_config,
            &adc_handle
        )
    );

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

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED

    adc_cali_curve_fitting_config_t config = {
        .unit_id = ADC_UNIT_USED,
        .chan = ADC_CHANNEL,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12
    };

    if (adc_cali_create_scheme_curve_fitting(
            &config,
            &cali_handle
        ) == ESP_OK) {

        adc_calibrated = true;
    }

#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED

    adc_cali_line_fitting_config_t config = {
        .unit_id = ADC_UNIT_USED,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12
    };

    if (adc_cali_create_scheme_line_fitting(
            &config,
            &cali_handle
        ) == ESP_OK) {

        adc_calibrated = true;
    }

#endif

    ESP_LOGI(TAG, "ADC inicializado en GPIO34");
}

/* =========================
   LEER TENSION
   ========================= */

static float read_voltage(void)
{
    int raw = 0;
    int millivolts = 0;

    ESP_ERROR_CHECK(
        adc_oneshot_read(
            adc_handle,
            ADC_CHANNEL,
            &raw
        )
    );

    if (adc_calibrated) {

        ESP_ERROR_CHECK(
            adc_cali_raw_to_voltage(
                cali_handle,
                raw,
                &millivolts
            )
        );

    } else {

        millivolts = raw * 3300 / 4095;
    }

    return (millivolts / 1000.0f)
           * DIVIDER_RATIO;
}

/* =========================
   PROMEDIO DE LECTURAS
   ========================= */

static float read_average(void)
{
    float sum = 0.0f;

    for (int i = 0; i < SAMPLE_COUNT; i++) {

        sum += read_voltage();

        vTaskDelay(pdMS_TO_TICKS(2));
    }

    return sum / SAMPLE_COUNT;
}

/* =========================
   CALIBRAR CERO
   ========================= */

void weight_tare(void)
{
    zero_voltage = read_average();

    object_present = false;

    ESP_LOGI(
        TAG,
        "Cero calibrado: %.6f V",
        zero_voltage
    );
}

/* =========================
   CALIBRAR PESO
   ========================= */

bool weight_calibrate(float known_weight_g)
{
    if (known_weight_g <= 0.0f) {
        return false;
    }

    float measured_voltage = read_average();

    float delta_voltage =
        measured_voltage - zero_voltage;

    if (fabsf(delta_voltage) < 0.0001f) {

        ESP_LOGE(TAG, "Variacion insuficiente");

        return false;
    }

    grams_per_volt =
        known_weight_g / delta_voltage;

    ESP_LOGI(
        TAG,
        "Calibracion: %.3f g/V",
        grams_per_volt
    );

    return true;
}

/* =========================
   LEER PESO
   ========================= */

float weight_read_grams(void)
{
    if (grams_per_volt == 0.0f) {
        return 0.0f;
    }

    float voltage = read_average();

    return (voltage - zero_voltage)
           * grams_per_volt;
}

/* =========================
   DETECTAR CAJA
   ========================= */

bool weight_detect(bool *present)
{
    float weight = weight_read_grams();

    bool new_state = object_present;

    if (!object_present && weight >= DETECT_G) {

        new_state = true;
    }
    else if (object_present && weight < RELEASE_G) {

        new_state = false;
    }

    bool changed =
        new_state != object_present;

    object_present = new_state;

    if (present != NULL) {
        *present = object_present;
    }

    if (changed) {

        ESP_LOGI(
            TAG,
            "Caja %s: %.2f gramos",
            object_present ? "detectada" : "retirada",
            weight
        );
    }

    return changed;
}
