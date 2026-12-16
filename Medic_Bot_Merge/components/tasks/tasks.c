#include "tasks.h"

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "motor_controller.h"
#include "sensor_controller.h"
#include "wifi.h"

#define PERIODO_CONTROL_MS       20
#define PERIODO_SENSORES_MS      50
#define PERIODO_PESO_MS        1000

// ===============================================================
// Variables y estructuras compartidas entre tareas
// ===============================================================

static const char *TAG = "MEDICBOT_TASKS";

typedef enum {
    ESTADO_RETORNO,
    ESTADO_PETICION,
} estado_avance_t;

typedef struct {
    datos_sensor_t datos;
    SemaphoreHandle_t mutex;
} datos_compartidos_t;

static estado_avance_t s_estado_avance = ESTADO_RETORNO;
static uint8_t s_estanteria = 0;
static datos_compartidos_t s_datos_compartidos = {0};

static bool leer_datos_compartidos(datos_sensor_t *salida, TickType_t timeout)
{
    if (s_datos_compartidos.mutex == NULL || salida == NULL) {
        return false;
    }

    if (xSemaphoreTake(s_datos_compartidos.mutex, timeout) != pdTRUE) {
        return false;
    }

    *salida = s_datos_compartidos.datos;
    xSemaphoreGive(s_datos_compartidos.mutex);
    return true;
}

static bool escribir_lectura_sensores(const datos_sensor_t *lectura, TickType_t timeout)
{
    if (s_datos_compartidos.mutex == NULL || lectura == NULL) {
        return false;
    }

    if (xSemaphoreTake(s_datos_compartidos.mutex, timeout) != pdTRUE) {
        return false;
    }

    s_datos_compartidos.datos.ultrasonido = lectura->ultrasonido;
    s_datos_compartidos.datos.imu = lectura->imu;
    s_datos_compartidos.datos.ultrasonido_valido = lectura->ultrasonido_valido;
    s_datos_compartidos.datos.imu_valido = lectura->imu_valido;
    s_datos_compartidos.datos.infrarrojo = lectura->infrarrojo;
    s_datos_compartidos.datos.timestamp_us = lectura->timestamp_us;
    xSemaphoreGive(s_datos_compartidos.mutex);
    return true;
}

static void actualizar_peso_compartido(bool peso)
{
    if (s_datos_compartidos.mutex == NULL ||
        xSemaphoreTake(s_datos_compartidos.mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        return;
    }

    s_datos_compartidos.datos.peso = peso;
    xSemaphoreGive(s_datos_compartidos.mutex);
}

static void tarea_actualizar_sensores(void *pvParameters)
{
    (void)pvParameters;
    TickType_t ultima_activacion = xTaskGetTickCount();
    const TickType_t periodo = pdMS_TO_TICKS(PERIODO_SENSORES_MS);

    for (;;) {
        datos_sensor_t lectura = {0};
        sensor_controller_task(&lectura);
        (void)escribir_lectura_sensores(&lectura, pdMS_TO_TICKS(10));
        vTaskDelayUntil(&ultima_activacion, periodo);
    }
}

static void tarea_actualizar_peso(void *pvParameters)
{
    (void)pvParameters;
    TickType_t ultima_activacion = xTaskGetTickCount();
    const TickType_t periodo = pdMS_TO_TICKS(PERIODO_PESO_MS);
    bool peso_presente = false;

    for (;;) {
        sensor_controller_read_weight(&peso_presente);
        actualizar_peso_compartido(peso_presente);
        vTaskDelayUntil(&ultima_activacion, periodo);
    }
}

static void tarea_wifi(void *pvParameters)
{
    (void)pvParameters;
    wifi_init_sta();
    vTaskDelete(NULL);
}

static void tarea_controlador_motores(void *pvParameters)
{
    (void)pvParameters;
    TickType_t ultima_activacion = xTaskGetTickCount();
    const TickType_t periodo = pdMS_TO_TICKS(PERIODO_CONTROL_MS);
    datos_sensor_t lectura = {0};

    for (;;) {
        if (!leer_datos_compartidos(&lectura, pdMS_TO_TICKS(5))) {
            lectura.imu_valido = false;
            lectura.ultrasonido_valido = false;
        }

        switch (s_estado_avance) {
            case ESTADO_RETORNO:
                (void)controller_retorno(lectura);
                break;
            case ESTADO_PETICION:
                (void)controller_peticion(lectura, s_estanteria);
                break;
            default:
                (void)controller_retorno(lectura);
                break;
        }

        vTaskDelayUntil(&ultima_activacion, periodo);
    }
}

void inicializador_tareas(void)
{
    motor_controller_init();

    s_datos_compartidos.mutex = xSemaphoreCreateMutex();
    if (s_datos_compartidos.mutex == NULL) {
        ESP_LOGE(TAG, "No se pudo crear el mutex de sensores; motores parados");
        return;
    }

    const esp_err_t sensor_err = sensor_controller_init();
    if (sensor_err != ESP_OK) {
        ESP_LOGE(TAG, "No se pudieron inicializar los sensores (%s); motores parados",
                 esp_err_to_name(sensor_err));
        return;
    }

    s_datos_compartidos.datos = (datos_sensor_t){0};
    BaseType_t sensores_ok = xTaskCreate(
        tarea_actualizar_sensores, "MedicBot sensores", 4096, NULL, 3, NULL
    );
    BaseType_t peso_ok = xTaskCreate(
        tarea_actualizar_peso, "MedicBot peso", 4096, NULL, 1, NULL
    );
    BaseType_t control_ok = xTaskCreate(
        tarea_controlador_motores, "MedicBot control", 4096, NULL, 4, NULL
    );
    BaseType_t wifi_ok = xTaskCreate(
        tarea_wifi, "MedicBot WiFi", 4096, NULL, 1, NULL
    );

    if (sensores_ok != pdPASS || control_ok != pdPASS) {
        motor_controller_stop();
        ESP_LOGE(TAG, "No se pudieron crear las tareas principales; motores parados");
    }
    if (peso_ok != pdPASS) {
        ESP_LOGW(TAG, "No se pudo crear la tarea de peso");
    }
    if (wifi_ok != pdPASS) {
        ESP_LOGW(TAG, "No se pudo crear la tarea Wi-Fi; el control local sigue disponible");
    }
}
