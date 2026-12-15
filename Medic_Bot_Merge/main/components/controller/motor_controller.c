#include "controller.h"

#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

typedef enum {
    ESTADO_INICIAL,
    ESTADO_EJECTUANDO_PASO,
    ESTADO_BLOQUEADO_OBSTACULO,
    ESTADO_AVANCE_FINALIZADO,
} estado_avance_t;

static estado_avance_t s_estado_avance_peticion = ESTADO_INICIAL;
static estado_avance_t s_estado_avance_retorno = ESTADO_INICIAL;

static float PASO_AVANCE_CM = 2.0f; // Distancia a avanzar en cada paso
static float UMBRAL_OBSTACULO_CM = 8.0f; // Distancia mínima para detectar un obstáculo
static int TIEMPO_ESPERA_PASO_MS = 100; // Tiempo de espera entre pasos
static bool s_aviso_iot_enviado = false; // Bandera para evitar enviar múltiples avisos de obstáculo

void controller_init(void) {
    // Inicializar los motores
    driver_motor_init();
}

bool controller_retorno(datos_sensor_t datos) {
    // Aquí puedes implementar la lógica principal del controlador
    // Por ejemplo, leer sensores y controlar los motores en consecuencia

    rotar(-datos.imu.rotacion_z);

    float posicion = sqrt(datos.imu.aceleracion_x * datos.imu.aceleracion_x + datos.imu.aceleracion_y * datos.imu.aceleracion_y);

    if (datos->ultrasonido > 0.0f && datos->ultrasonido < UMBRAL_OBSTACULO_CM) {
        detener_motores();
        s_estado_avance_retorno = ESTADO_BLOQUEADO_OBSTACULO;

        if (!s_aviso_iot_enviado) {
            // Avisar al usuario mediante IoT (MQTT / HTTP) que hay un obstaculo
            s_aviso_iot_enviado = true;
        }
        return false;
    }

    if (posicion < PASO_AVANCE_CM) {
        s_estado_avance_retorno = ESTADO_AVANCE_FINALIZADO;
    }

    // Camino despejado: limpiar bandera de aviso previo
    s_aviso_iot_enviado = false;

    // 3. Avance paso a paso controlado
    switch (s_estado_avance_retorno) {
        case ESTADO_INICIAL:
            // Iniciar el avance paso a paso
            s_estado_avance_retorno = ESTADO_EJECTUANDO_PASO;
            break;
        case ESTADO_BLOQUEADO_OBSTACULO:
            break; // No hacer nada hasta que el obstáculo desaparezca
        case ESTADO_EJECTUANDO_PASO:
            // Se comprueba ultrasonido justo antes de cada paso fijo
            mover_adelante(PASO_AVANCE_CM);
            s_estado_avance_retorno = ESTADO_EJECUTANDO_PASO;
            vTaskDelay(pdMS_TO_TICKS(TIEMPO_ESPERA_PASO_MS)); // Esperar a que el paso se complete
            break;
        case ESTADO_AVANCE_FINALIZADO:

            // Avance finalizado, detener motores
            mover_adelante(posicion); // Avanzar la distancia restante
            rotar(-datos.imu.rotacion_z); // Ajustar rotación final
            s_estado_avance_retorno = ESTADO_INICIAL; // Reiniciar estado
            return true; // Indicar que el avance ha finalizado
        default:
            break;
    }

    return false;
}

void controller_peticion(datos_sensor_t datos, uint8_t estanteria) {
    // Aquí puedes implementar la lógica para manejar la petición de avance
    // Por ejemplo, leer sensores y controlar los motores en consecuencia

    if (datos->ultrasonido > 0.0f && datos->ultrasonido < UMBRAL_OBSTACULO_CM) {
        detener_motores();
        s_estado_avance_peticion = ESTADO_BLOQUEADO_OBSTACULO;

        if (!s_aviso_iot_enviado) {
            // Avisar al usuario mediante IoT (MQTT / HTTP) que hay un obstaculo
            s_aviso_iot_enviado = true;
        }
        return false;
    }

    if (datos.contador_pasos >= PASO_AVANCE_CM) {
        s_estado_avance_peticion = ESTADO_AVANCE_FINALIZADO;
    }

    // Camino despejado: limpiar bandera de aviso previo
    s_aviso_iot_enviado = false;

    // 3. Avance paso a paso controlado
    switch (s_estado_avance_peticion) {
        case ESTADO_INICIAL:
            // Iniciar el avance paso a paso
            s_estado_avance_peticion = ESTADO_EJECTUANDO_PASO;
            break;
        case ESTADO_BLOQUEADO_OBSTACULO:
            break; // No hacer nada hasta que el obstáculo desaparezca
        case ESTADO_EJECTUANDO_PASO:
            // Se comprueba ultrasonido justo antes de cada paso fijo
            mover_adelante(PASO_AVANCE_CM);
            s_estado_avance_peticion = ESTADO_EJECUTANDO_PASO;
            vTaskDelay(pdMS_TO_TICKS(TIEMPO_ESPERA_PASO_MS)); // Esperar a que el paso se complete
            break;
        case ESTADO_AVANCE_FINALIZADO:
            return true; // Indicar que el avance ha finalizado
        default:
            break;
    }

    return false;


}

static void controller_test(void) {
    // Función de prueba para verificar el funcionamiento de los sensores y motores

    // Probar el sensor de peso
    weight_tare();
    float peso = weight_read_grams();
    printf("Peso inicial: %.2f gramos\n", peso);

    // Probar el sensor ultrasónico
    float distancia = ultrasonic();
    printf("Distancia medida: %.2f cm\n", distancia);

    // Probar el sensor infrarrojo
    bool linea_detectada = infrared();
    printf("Línea detectada: %s\n", linea_detectada ? "Sí" : "No");

    // Probar los motores
    mover_adelante(10.0f);
    vTaskDelay(pdMS_TO_TICKS(1000));
    rotar(90.0f);
    vTaskDelay(pdMS_TO_TICKS(1000));
    detener();
}