// ============================
// Bibliotecas personalizadas
// ============================

#include "motor_controller.h"
#include "iot_controller.h"
#include "sensor_controller.h"
#include "wifi.h"

// ============================
// Bibliotecas del sistema
// ============================

#include <stdio.h>
#include "task.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// ============================
// Estructuras de datos para sensores
// ============================

typedef struct {
    float aceleracion_x;
    float aceleracion_y;
    float rotacion_z;
} imu_t;

typedef struct {
    float ultrasonido;
    imu_t imu;
    bool infrarrojo;
    bool peso;
    uint8_t infracontador;
} datos_sensor_t;

// ============================
// Estados del controlador de avance
// ============================

typedef enum {
    ESTADO_RETORNO,
    ESTADO_PETICION,
} estado_avance_t;

estado_avance_t s_estado_avance = ESTADO_RETORNO;

// ============================
// Objeto Protegido para compartir datos entre tareas
// ============================

typedef struct {
    datos_sensor_t datos;
    SemaphoreHandle_t mutex;
} datos_compartidos_t;

datos_compartidos_t datos_compartidos = {
    .mutex = NULL,
    .datos = {
        .ultrasonido = 0.0f,
        .imu = {0.0f, 0.0f, 0.0f, 0.0f},
        .infrarrojo = false,
        .peso = false
        .
    }
};

static bool leer_datos_compartidos(datos_sensor_t *salida, TickType_t timeout)
{
    if (datos_compartidos.mutex == NULL || salida == NULL) {
        return false;
    }

    if (xSemaphoreTake(datos_compartidos.mutex, timeout) == pdTRUE) {
        *salida = datos_compartidos.datos; // Región crítica: copia rápida
        xSemaphoreGive(datos_compartidos.mutex);
        return true;
    }
    return false;
}


static bool escribir_datos_compartidos(const datos_sensor_t *entrada, TickType_t timeout)
{
    if (datos_compartidos.mutex == NULL || entrada == NULL) {
        return false;
    }

    if (xSemaphoreTake(datos_compartidos.mutex, timeout) == pdTRUE) {
        datos_compartidos.datos = *entrada; // Región crítica: copia rápida
        xSemaphoreGive(datos_compartidos.mutex);
        return true;
    }
    return false;
}

// ============================
// Tareas de FreeRTOS
// ============================

static void tarea_controlador_motores(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(500);
    datos_sensor_t copia_local = {0};

    for (;;) {
        switch (s_estado_avance) {
            case ESTADO_RETORNO:
                if (leer_datos_compartidos(&copia_local, pdMS_TO_TICKS(100))) {
                    controller_retorno(copia_local);
                }
                break;
            case ESTADO_PETICION:
                if (leer_datos_compartidos(&copia_local, pdMS_TO_TICKS(100))) {
                    controller_peticion(copia_local);
                }
                break;
            default:
                break;
        }
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

static void tarea_actualizar_iot(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(1000);

    for (;;) {
        // Aquí se puede implementar la lógica para actualizar los datos en ThingsBoard
        // Por ejemplo, leer sensores y enviar los datos a través de MQTT
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

static void tarea_actualizar_sensores(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(400);
    datos_sensor_t nueva_lectura = {0};

    for (;;) {
        // Leer sensores (IMU por I2C, ultrasonido, infrarrojo, peso) hacia nueva_lectura
        sensor_controller_task(&nueva_lectura);
        escribir_datos_compartidos(&nueva_lectura, pdMS_TO_TICKS(100));
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

// ============================
// Inicialización de tareas
// ============================

void inicializador_tareas(){

    wifi_init_sta();    

    init_controller();
    init_iot_controller();
    init_sensor_controller();

    xTaskCreate(tarea_actualizar_sensores, "Tarea Actualizar Sensores", configMINIMAL_STACK_SIZE * 2, NULL, 3, NULL);
    xTaskCreate(tarea_controlador_motores, "Tarea Controlador", configMINIMAL_STACK_SIZE * 2, NULL, 2, NULL);
    xTaskCreate(tarea_actualizar_iot, "Tarea Actualizar IoT", configMINIMAL_STACK_SIZE * 2, NULL, 1, NULL);
}