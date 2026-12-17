#include "motor_controller.h"

#include <math.h>

#include "driver_motor.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "motor_ctrl";

// Intervalo minimo entre logs periodicos (500 ms) para no saturar UART
#define LOG_INTERVALO_US            500000

// Ajustes iniciales para motores amarillos DC sin encoder.
// Afinar estas constantes con el robot apoyado en el suelo.

#define VELOCIDAD_BASE_PWM          120
#define VELOCIDAD_MIN_PWM           120
#define VELOCIDAD_MAX_PWM           255

#define DT                          0.02f // 20 ms (50 Hz)
#define UMBRAL_OBSTACULO_CM         5.0f

static uint8_t infracontador = 0;

// =============================================
// PARAMETROS PID
// =============================================

// PID rotacion Z
float KpZ = 2.0f;
float KiZ = 0.1f;
float KdZ = 0.0f;

// =============================================
// ESTRUCTURA DE DATOS PARA EL CONTROLADOR PID
// =============================================

typedef struct {

    float integral;
    float error_anterior;
    float salida;

} PID_t;

PID_t PID_Z = {0};

// =============================================
// DECLARACION ANTICIPADA DE FUNCIONES AUXILIARES
// =============================================

static float limitar(float valor, float minimo, float maximo);

// =============================================
// FUNCIONES AUXILIARES PARA EL CONTROLADOR PID
// =============================================

float calcular_PID(float medida, PID_t *pid, float Kp, float Ki, float Kd)
{
    // Objetivo = 0
    float error = -medida;

    // Integral
    pid->integral += error * DT;

    pid->integral = limitar(pid->integral, -100.0f, 100.0f);

    // Derivada
    float derivada = (error - pid->error_anterior) / DT;

    // PID
    pid->salida = Kp * error + Ki * pid->integral + Kd * derivada;

    pid->error_anterior = error;

    return pid->salida;
}

void calcular_PWM_motores(float imu, int *vel_izq, int *vel_der)
{
    if (vel_izq == NULL || vel_der == NULL) {
        return;
    }

    float correccion_Z = calcular_PID(imu, &PID_Z, KpZ, KiZ, KdZ);

    float pwm_izq = VELOCIDAD_BASE_PWM - correccion_Z;
    float pwm_der = VELOCIDAD_BASE_PWM + correccion_Z;

    pwm_izq = limitar(pwm_izq, VELOCIDAD_MIN_PWM, VELOCIDAD_MAX_PWM);
    pwm_der = limitar(pwm_der, VELOCIDAD_MIN_PWM, VELOCIDAD_MAX_PWM);

    *vel_izq = (int)pwm_izq;
    *vel_der = (int)pwm_der;
}

// =============================================
// FUNCIONES AUXILIARES DEL CONTROLADOR DE MOTORES
// =============================================

static float limitar(float valor, float minimo, float maximo)
{
    if (valor < minimo) return minimo;
    if (valor > maximo) return maximo;
    return valor;
}

static bool estado_anterior_infra = false;

void contar (bool dato, bool delante){

    if (dato && !estado_anterior_infra && delante) {
        infracontador++;
    } else if (dato && !estado_anterior_infra && !delante) {
        infracontador--;
    }

    estado_anterior_infra = dato;
}

static bool controlar_avance(datos_sensor_t datos)
{
    static int64_t ultimo_log_us = 0;
    int64_t ahora_us = esp_timer_get_time();
    bool log_toca = (ultimo_log_us == 0) || ((ahora_us - ultimo_log_us) >= LOG_INTERVALO_US);

    if (datos.ultrasonido <= UMBRAL_OBSTACULO_CM) {
        motores_set_velocidad(0, 0);
        if (log_toca) {
            ESP_LOGW(TAG, "Parado por obstaculo: dist=%.1f cm (umbral=%.1f cm)",
                     datos.ultrasonido, UMBRAL_OBSTACULO_CM);
            ultimo_log_us = ahora_us;
        }
        return true;
    }

    int velocidad_izq = 0;
    int velocidad_der = 0;

    if (!datos.peso && infracontador < datos.iotcontador) {
        calcular_PWM_motores(datos.imu, &velocidad_izq, &velocidad_der);
        motores_set_velocidad(velocidad_izq, velocidad_der);
        contar(datos.infrarrojo, true);

    } else if (datos.peso && infracontador > 0) {
        calcular_PWM_motores(datos.imu, &velocidad_izq, &velocidad_der);
        motores_set_velocidad(-velocidad_der, -velocidad_izq);
        contar(datos.infrarrojo, false);

    } else {
        motores_set_velocidad(0, 0);
        return true;
    }

    if (log_toca) {
        ESP_LOGI(TAG, "dist=%.1f cm | gz=%.2f | PWM_L=%d PWM_R=%d",
                 datos.ultrasonido,
                 datos.imu,
                 velocidad_izq,
                 velocidad_der);
        ultimo_log_us = ahora_us;
    }

    return false;
}


void motor_controller_init(void)
{
    motores_init();
    motores_set_velocidad(0, 0);
    ESP_LOGI(TAG, "Controlador de motores inicializado");
}

void motor_controller_stop(void)
{
    motores_set_velocidad(0, 0);
    ESP_LOGI(TAG, "Motores detenidos manualmente");
}

bool controller_retorno(datos_sensor_t datos)
{
    return controlar_avance(datos);
}

bool controller_peticion(datos_sensor_t datos, uint8_t estanteria)
{
    (void)estanteria;
    return controlar_avance(datos);
}