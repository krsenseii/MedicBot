#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "i2cdev.h"
#include "mpu6050.h"

#define I2C_PORT      0
#define SDA_GPIO      21
#define SCL_GPIO      22

#define RAD_TO_DEG    57.2957795f
#define ALPHA         0.98f        // Peso del giroscopio en el filtro complementario
#define CALIB_SAMPLES 100

static const char *TAG = "MPU6050_ANGLES";

static mpu6050_dev_t dev = { 0 };
static float init_roll;
static float init_roll;
static float init_pitch;
static float gx_offset;
static float gy_offset;
static float gz_offset;
static float roll;
static float pitch;
static float yaw;
static int64_t last_time_us;

void imu_init(void){

    ESP_ERROR_CHECK(i2cdev_init());
    ESP_ERROR_CHECK(mpu6050_init_desc(&dev, MPU6050_I2C_ADDRESS_LOW, I2C_PORT, SDA_GPIO, SCL_GPIO));
    ESP_ERROR_CHECK(mpu6050_init(&dev));

    // 1. Calibrar referencia inicial (mantener el sensor inmóvil ~1 s)
    ESP_LOGI(TAG, "Calibrando posicion inicial... No muevas el sensor.");
    float sum_roll = 0.0f, sum_pitch = 0.0f;
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    int valid_samples = 0;

    while (valid_samples < CALIB_SAMPLES) {
        mpu6050_acceleration_t accel = { 0 };
        mpu6050_rotation_t gyro = { 0 };

        if (mpu6050_get_motion(&dev, &accel, &gyro) == ESP_OK) {
            float r = atan2f(accel.y, accel.z) * RAD_TO_DEG;
            float p = atan2f(-accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z)) * RAD_TO_DEG;

            sum_roll  += r;
            sum_pitch += p;
            sum_gx    += gyro.x;
            sum_gy    += gyro.y;
            sum_gz    += gyro.z;
            valid_samples++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    init_roll  = sum_roll / CALIB_SAMPLES;
    init_pitch = sum_pitch / CALIB_SAMPLES;
    gx_offset  = sum_gx / CALIB_SAMPLES;
    gy_offset  = sum_gy / CALIB_SAMPLES;
    gz_offset  = sum_gz / CALIB_SAMPLES;

    roll = init_roll;
    pitch = init_pitch;
    yaw = 0.0f;

    last_time_us = esp_timer_get_time();
    ESP_LOGI(TAG, "Referencia fijada (0 deg).");

}

float imu_read_rotation_z(void)
{

    // 2. Bucle de lectura y cálculo de desviación

    mpu6050_acceleration_t accel = { 0 };
    mpu6050_rotation_t gyro = { 0 };

    if (mpu6050_get_motion(&dev, &accel, &gyro) == ESP_OK) {
        int64_t now_us = esp_timer_get_time();
        float dt = (now_us - last_time_us) / 1000000.0f;
        last_time_us = now_us;

        // Velocidad angular corregida (dps)
        float gx = gyro.x - gx_offset;
        float gy = gyro.y - gy_offset;
        float gz = gyro.z - gz_offset;

        // Ángulos instantáneos desde el acelerómetro
        float accel_roll  = atan2f(accel.y, accel.z) * RAD_TO_DEG;
        float accel_pitch = atan2f(-accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z)) * RAD_TO_DEG;

        // Filtro complementario para Roll y Pitch
        roll  = ALPHA * (roll + gx * dt) + (1.0f - ALPHA) * accel_roll;
        pitch = ALPHA * (pitch + gy * dt) + (1.0f - ALPHA) * accel_pitch;

        // Integración del giroscopio para Yaw (con pequeña zona muerta para reducir deriva)
        if (fabsf(gz) > 0.5f) {
            yaw += gz * dt;
        }

        // Desviación respecto a la posición inicial
        float delta_yaw   = yaw;

        return delta_yaw;
    }

    return 0.0;
    vTaskDelay(pdMS_TO_TICKS(10)); // Muestreo a ~100 Hz
    
}