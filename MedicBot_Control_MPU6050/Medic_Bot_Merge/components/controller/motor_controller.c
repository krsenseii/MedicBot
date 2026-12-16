#include "motor_controller.h"

#include <math.h>

#include "driver_motor.h"
#include "esp_timer.h"

// Ajustes iniciales para motores amarillos DC sin encoder.
// Afinar estas constantes con el robot apoyado en el suelo.
#define VELOCIDAD_BASE_PWM          180
#define CORRECCION_MAX_PWM           65
#define GANANCIA_RUMBO_P              4.0f
#define GANANCIA_GIRO_D               0.8f
#define UMBRAL_OBSTACULO_CM          25.0f
#define UMBRAL_REANUDAR_CM           30.0f
#define MUESTRAS_LIBRES_REANUDAR      3
#define SENSOR_TIMEOUT_US        300000LL

static bool s_obstaculo_bloqueado = false;
static bool s_rumbo_inicializado = false;
static float s_rumbo_objetivo_deg = 0.0f;
static unsigned int s_muestras_libres = 0;
static int64_t s_ultima_muestra_libre_us = 0;

static float limitar(float valor, float minimo, float maximo)
{
    if (valor < minimo) return minimo;
    if (valor > maximo) return maximo;
    return valor;
}

static float normalizar_angulo(float angulo_deg)
{
    while (angulo_deg > 180.0f) angulo_deg -= 360.0f;
    while (angulo_deg < -180.0f) angulo_deg += 360.0f;
    return angulo_deg;
}

static bool controlar_avance(datos_sensor_t datos)
{
    const int64_t ahora_us = esp_timer_get_time();
    const int64_t edad_sensor_us = ahora_us - datos.timestamp_us;

    // Si la IMU o el ultrasónico dejan de dar datos, dejar los motores parados.
    if (!datos.imu_valido || !datos.ultrasonido_valido ||
        datos.timestamp_us <= 0 || edad_sensor_us < 0 ||
        edad_sensor_us > SENSOR_TIMEOUT_US) {
        detener();
        return true;
    }

    if (datos.ultrasonido <= UMBRAL_OBSTACULO_CM) {
        s_obstaculo_bloqueado = true;
        s_muestras_libres = 0;
        s_ultima_muestra_libre_us = datos.timestamp_us;
        detener();
        return true;
    }

    if (s_obstaculo_bloqueado) {
        // Histeresis a 30 cm y tres lecturas nuevas para evitar reanudar por ruido.
        if (datos.ultrasonido < UMBRAL_REANUDAR_CM) {
            s_muestras_libres = 0;
            s_ultima_muestra_libre_us = datos.timestamp_us;
            detener();
            return true;
        }

        if (datos.timestamp_us != s_ultima_muestra_libre_us) {
            s_ultima_muestra_libre_us = datos.timestamp_us;
            s_muestras_libres++;
        }

        if (s_muestras_libres < MUESTRAS_LIBRES_REANUDAR) {
            detener();
            return true;
        }

        s_obstaculo_bloqueado = false;
        s_muestras_libres = 0;
    }

    if (!s_rumbo_inicializado) {
        s_rumbo_objetivo_deg = datos.imu.rumbo_z_deg;
        s_rumbo_inicializado = true;
    }

    // Error positivo: el robot ha girado a la izquierda; acelerar la rueda
    // izquierda y frenar la derecha lo devuelve hacia el rumbo inicial.
    const float error_rumbo_deg = normalizar_angulo(
        datos.imu.rumbo_z_deg - s_rumbo_objetivo_deg
    );
    float correccion_pwm = GANANCIA_RUMBO_P * error_rumbo_deg
                        - GANANCIA_GIRO_D * datos.imu.rotacion_z;
    correccion_pwm = limitar(correccion_pwm,
                             -CORRECCION_MAX_PWM,
                             CORRECCION_MAX_PWM);

    const int velocidad_izq = (int)limitar(
        VELOCIDAD_BASE_PWM + correccion_pwm, 0.0f, 255.0f
    );
    const int velocidad_der = (int)limitar(
        VELOCIDAD_BASE_PWM - correccion_pwm, 0.0f, 255.0f
    );

    motores_set_velocidad(velocidad_izq, velocidad_der);
    return false;
}

void motor_controller_init(void)
{
    motores_init();
    s_obstaculo_bloqueado = false;
    s_rumbo_inicializado = false;
    s_rumbo_objetivo_deg = 0.0f;
    s_muestras_libres = 0;
    s_ultima_muestra_libre_us = 0;
    detener();
}

void motor_controller_stop(void)
{
    detener();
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
