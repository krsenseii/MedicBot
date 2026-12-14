#include "controller.h"

#include "driver_motor.h"
#include "ultrasonic.h"
#include "infrared.h"
#include "weight_sensor.h"

void controller_init(void) {
    // Inicializar los motores
    driver_motor_init();

    // Inicializar el sensor de peso
    weight_init();

    // Inicializar el sensor ultrasónico
    ultrasonic();

    // Inicializar el sensor infrarrojo
    infrared();
}

void controller_task(void) {
    // Aquí puedes implementar la lógica principal del controlador
    // Por ejemplo, leer sensores y controlar los motores en consecuencia

    while (1) {
        // Leer el peso
        float peso = weight_read_grams();

        // Leer la distancia ultrasónica
        float distancia = ultrasonic();

        // Leer el estado del sensor infrarrojo
        bool linea_detectada = infrared();

        // Lógica de control basada en las lecturas de los sensores
        if (peso > 100.0f) {
            // Si el peso es mayor a 100 gramos, detener los motores
            detener();
        } else if (distancia < 20.0f) {
            // Si hay un obstáculo a menos de 20 cm, girar a la derecha
            rotar(90.0f);
        } else if (linea_detectada) {
            // Si se detecta una línea negra, avanzar lentamente
            mover_adelante(10.0f);
        } else {
            // Avanzar normalmente
            mover_adelante(20.0f);
        }

        // Esperar un tiempo antes de la siguiente iteración
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void controller_test(void) {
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