#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"

#include "driver/ledc.h"

// ==========================================
// 1. CONFIGURACIÓN DE PINES (Solo 4 pines)
// ==========================================

// ==========================================
// Importante: Ajustar estos valores según los pines conectados en el robot.
// ==========================================

#define MOTOR_IZQ_IN1 GPIO_NUM_25
#define MOTOR_IZQ_IN2 GPIO_NUM_33
#define MOTOR_DER_IN3 GPIO_NUM_26
#define MOTOR_DER_IN4 GPIO_NUM_27

// ==========================================
// 2. CALIBRACIÓN DEL ROBOT (¡Ajustar según pruebas!)
// ==========================================

// ==========================================
// Importante: Ajustar estos valores según las pruebas de calibración del robot.
// ==========================================



// Velocidad base de los motores (0 a 255)
// Se puede ajustar para que el robot avance más rápido o más lento, pero no tocarlo demasiado
#define VELOCIDAD_BASE 200 

// Cuántos milisegundos tarda el robot en avanzar 1 centímetro a VELOCIDAD_BASE
#define MS_POR_CM 35.0f    

// Cuántos milisegundos tarda el robot en girar 1 grado sobre su eje a VELOCIDAD_BASE
#define MS_POR_GRADO 6.5f  

















// ==========================================
// CONFIGURACIÓN INTERNA PWM (LEDC)
// ==========================================

#define LEDC_TIMER      LEDC_TIMER_0
#define LEDC_MODE       LEDC_LOW_SPEED_MODE
#define LEDC_RES        LEDC_TIMER_8_BIT // Resolución de 0 a 255
#define LEDC_FREQ       1000             // 1 kHz (ideal para motores DC)

// Es un periferico de 4 canales, cada motor tiene 2 canales para controlar sentido y velocidad
// Es similar al convertidor digital a analógico (DAC)
#define CH_IZQ_1        LEDC_CHANNEL_0
#define CH_IZQ_2        LEDC_CHANNEL_1
#define CH_DER_1        LEDC_CHANNEL_2
#define CH_DER_2        LEDC_CHANNEL_3

// Inicializa los 4 canales PWM
void motores_init(void) {
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_MODE,
        .timer_num        = LEDC_TIMER,
        .duty_resolution  = LEDC_RES,
        .freq_hz          = LEDC_FREQ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // Configuración de los 4 canales PWM para los motores
    int pines[4] = {MOTOR_IZQ_IN1, MOTOR_IZQ_IN2, MOTOR_DER_IN3, MOTOR_DER_IN4};
    ledc_channel_t canales[4] = {CH_IZQ_1, CH_IZQ_2, CH_DER_1, CH_DER_2};

    for (int i = 0; i < 4; i++) {
        ledc_channel_config_t ledc_channel = {
            .speed_mode     = LEDC_MODE,
            .channel        = canales[i],
            .timer_sel      = LEDC_TIMER,
            .intr_type      = LEDC_INTR_DISABLE,
            .gpio_num       = pines[i],
            .duty           = 0,
            .hpoint         = 0
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
    }
}

// Función auxiliar para controlar velocidad y sentido de cada motor (-255 a 255)
void set_velocidad_motores(int vel_izq, int vel_der) {

    // Control Motor Izquierdo 
    if (vel_izq > 0) {
        ledc_set_duty(LEDC_MODE, CH_IZQ_1, vel_izq);
        ledc_set_duty(LEDC_MODE, CH_IZQ_2, 0);
    } else if (vel_izq < 0) {
        ledc_set_duty(LEDC_MODE, CH_IZQ_1, 0);
        ledc_set_duty(LEDC_MODE, CH_IZQ_2, -vel_izq);
    } else {
        ledc_set_duty(LEDC_MODE, CH_IZQ_1, 0);
        ledc_set_duty(LEDC_MODE, CH_IZQ_2, 0);
    }

    // Control Motor Derecho
    if (vel_der > 0) {
        ledc_set_duty(LEDC_MODE, CH_DER_1, vel_der);
        ledc_set_duty(LEDC_MODE, CH_DER_2, 0);
    } else if (vel_der < 0) {
        ledc_set_duty(LEDC_MODE, CH_DER_1, 0);
        ledc_set_duty(LEDC_MODE, CH_DER_2, -vel_der);
    } else {
        ledc_set_duty(LEDC_MODE, CH_DER_1, 0);
        ledc_set_duty(LEDC_MODE, CH_DER_2, 0);
    }

    // Aplicar cambios en el hardware PWM esto no es instantáneo puede propagarse error
    ledc_update_duty(LEDC_MODE, CH_IZQ_1);
    ledc_update_duty(LEDC_MODE, CH_IZQ_2);
    ledc_update_duty(LEDC_MODE, CH_DER_1);
    ledc_update_duty(LEDC_MODE, CH_DER_2);
}

// ==========================================
// 3. FUNCIONES DE MOVIMIENTO POR DISTANCIA Y ÁNGULO
// ==========================================

void detener(void) {
    set_velocidad_motores(0, 0);
}

void mover_adelante(float distancia_cm) {
    if (distancia_cm <= 0) return;
    uint32_t tiempo_ms = (uint32_t)(distancia_cm * MS_POR_CM);
    
    set_velocidad_motores(VELOCIDAD_BASE, VELOCIDAD_BASE);
    vTaskDelay(pdMS_TO_TICKS(tiempo_ms));
    detener();
}

void mover_atras(float distancia_cm) {
    if (distancia_cm <= 0) return;
    uint32_t tiempo_ms = (uint32_t)(distancia_cm * MS_POR_CM);
    
    set_velocidad_motores(-VELOCIDAD_BASE, -VELOCIDAD_BASE);
    vTaskDelay(pdMS_TO_TICKS(tiempo_ms));
    detener();
}

// Grados positivos = Gira a la derecha | Grados negativos = Gira a la izquierda
void rotar(float grados) {
    if (grados == 0) return;
    
    float grados_abs = (grados > 0) ? grados : -grados;
    uint32_t tiempo_ms = (uint32_t)(grados_abs * MS_POR_GRADO);

    if (grados > 0) {
        // Giro sobre su eje a la derecha (Izquierdo adelante, Derecho atrás)
        set_velocidad_motores(VELOCIDAD_BASE, -VELOCIDAD_BASE);
    } else {
        // Giro sobre su eje a la izquierda (Izquierdo atrás, Derecho adelante)
        set_velocidad_motores(-VELOCIDAD_BASE, VELOCIDAD_BASE);
    }

    vTaskDelay(pdMS_TO_TICKS(tiempo_ms));
    detener();
}

void app_main(void){
    motores_init();
    vTaskDelay(pdMS_TO_TICKS(2500));
    while (1)
    {
        mover_adelante(2.0);
        vTaskDelay(pdMS_TO_TICKS(2000));
        mover_atras(2.0);
        vTaskDelay(pdMS_TO_TICKS(2000));
        rotar(90);
        vTaskDelay(pdMS_TO_TICKS(2000));
        rotar(-90);
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}