#include <stdio.h>

void init_sensor_controller(void) {
    // Inicializar los sensores
    weight_init();
    distance_init();
    infrared_init();
    imu_init();
}

void sensor_controller_task(datos_sensor_t *datos) {
    // Leer datos de los sensores y almacenarlos en la estructura de datos
    datos->peso = weight_detect();
    datos->ultrasonido = read_ultrasonic();
    datos->infrarrojo = read_infrared();
    datos->imu.aceleracion_x = imu_read_acceleration_x();
    datos->imu.aceleracion_y = imu_read_acceleration_y();
    datos->imu.rotacion_z = imu_read_rotation_z();
}