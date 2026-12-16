#include "imu.h"

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "driver/i2c_master.h"

// =====================================================
// CONFIGURACION
// =====================================================

#define I2C_PORT              I2C_NUM_0
#define I2C_SDA_PIN           GPIO_NUM_18
#define I2C_SCL_PIN           GPIO_NUM_19
#define I2C_FREQ_HZ           100000

#define MPU6050_ADDR          0x68

#define REG_PWR_MGMT_1        0x6B
#define REG_SMPLRT_DIV        0x19
#define REG_CONFIG            0x1A
#define REG_GYRO_CONFIG       0x1B
#define REG_ACCEL_CONFIG      0x1C
#define REG_ACCEL_XOUT_H      0x3B

#define ACCEL_SCALE           16384.0f
#define GYRO_SCALE            131.0f

#define CALIBRATION_SAMPLES   2000

static const char *TAG = "MPU6050";

// =====================================================
// ESTADO INTERNO I2C Y CALIBRACION
// =====================================================

static i2c_master_bus_handle_t bus_handle = NULL;
static i2c_master_dev_handle_t mpu_handle = NULL;
static bool s_imu_initialized = false;
static float s_yaw_deg = 0.0f;
static int64_t s_last_sample_us = 0;

typedef struct {
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
} mpu_offsets_t;

static mpu_offsets_t offsets = {0};

static float wrap_angle_deg(float angle)
{
    while (angle > 180.0f) angle -= 360.0f;
    while (angle < -180.0f) angle += 360.0f;
    return angle;
}

// =====================================================
// ESCRITURA Y LECTURA DE REGISTROS
// =====================================================

static esp_err_t mpu6050_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return i2c_master_transmit(mpu_handle, buf, sizeof(buf), 100);
}

static esp_err_t mpu6050_read_regs(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(mpu_handle, &reg, 1, data, len, 100);
}

static esp_err_t mpu6050_read_raw(
    int16_t *ax,
    int16_t *ay,
    int16_t *az,
    int16_t *temp,
    int16_t *gx,
    int16_t *gy,
    int16_t *gz)
{
    uint8_t data[14];

    esp_err_t err = mpu6050_read_regs(REG_ACCEL_XOUT_H, data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    *ax = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
    *ay = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
    *az = (int16_t)(((uint16_t)data[4] << 8) | data[5]);

    *temp = (int16_t)(((uint16_t)data[6] << 8) | data[7]);

    *gx = (int16_t)(((uint16_t)data[8] << 8) | data[9]);
    *gy = (int16_t)(((uint16_t)data[10] << 8) | data[11]);
    *gz = (int16_t)(((uint16_t)data[12] << 8) | data[13]);

    return ESP_OK;
}

static esp_err_t i2c_init(void)
{
    if (bus_handle != NULL && mpu_handle != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus_handle);
    if (err != ESP_OK) {
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };

    return i2c_master_bus_add_device(bus_handle, &dev_cfg, &mpu_handle);
}

static esp_err_t mpu6050_hw_init(void)
{
    esp_err_t err;

    ESP_LOGI(TAG, "Despertando MPU6050...");

    err = mpu6050_write_reg(REG_PWR_MGMT_1, 0x00);
    if (err != ESP_OK) return err;

    vTaskDelay(pdMS_TO_TICKS(500));

    // Frecuencia de muestreo: 200 Hz
    err = mpu6050_write_reg(REG_SMPLRT_DIV, 0x04);
    if (err != ESP_OK) return err;

    // Filtro digital
    err = mpu6050_write_reg(REG_CONFIG, 0x03);
    if (err != ESP_OK) return err;

    // Giroscopio +/- 250 grados/s
    err = mpu6050_write_reg(REG_GYRO_CONFIG, 0x00);
    if (err != ESP_OK) return err;

    // Acelerometro +/- 2g
    err = mpu6050_write_reg(REG_ACCEL_CONFIG, 0x00);
    if (err != ESP_OK) return err;

    ESP_LOGI(TAG, "MPU6050 inicializado correctamente");
    return ESP_OK;
}

// =====================================================
// CALIBRACION AUTOMATICA
// =====================================================

esp_err_t imu_calibrate(void)
{
    if (!s_imu_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "INICIANDO CALIBRACION");
    ESP_LOGI(TAG, "NO MOVER EL SENSOR");
    ESP_LOGI(TAG, "================================");

    int64_t sum_ax = 0, sum_ay = 0, sum_az = 0;
    int64_t sum_gx = 0, sum_gy = 0, sum_gz = 0;

    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        int16_t ax, ay, az, temp, gx, gy, gz;
        esp_err_t err = mpu6050_read_raw(&ax, &ay, &az, &temp, &gx, &gy, &gz);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Error durante calibracion: %s", esp_err_to_name(err));
            return err;
        }

        sum_ax += ax;
        sum_ay += ay;
        sum_az += az;
        sum_gx += gx;
        sum_gy += gy;
        sum_gz += gz;

        vTaskDelay(pdMS_TO_TICKS(5));

        if ((i + 1) % 500 == 0) {
            ESP_LOGI(TAG, "Progreso: %d / %d", i + 1, CALIBRATION_SAMPLES);
        }
    }

    offsets.ax = (float)sum_ax / CALIBRATION_SAMPLES;
    offsets.ay = (float)sum_ay / CALIBRATION_SAMPLES;
    offsets.az = ((float)sum_az / CALIBRATION_SAMPLES) - ACCEL_SCALE;

    offsets.gx = (float)sum_gx / CALIBRATION_SAMPLES;
    offsets.gy = (float)sum_gy / CALIBRATION_SAMPLES;
    offsets.gz = (float)sum_gz / CALIBRATION_SAMPLES;

    ESP_LOGI(TAG, "CALIBRACION COMPLETADA");
    ESP_LOGI(TAG, "Offsets ACC: X=%.2f Y=%.2f Z=%.2f", offsets.ax, offsets.ay, offsets.az);
    ESP_LOGI(TAG, "Offsets GYRO: X=%.2f Y=%.2f Z=%.2f", offsets.gx, offsets.gy, offsets.gz);

    s_yaw_deg = 0.0f;
    s_last_sample_us = esp_timer_get_time();

    return ESP_OK;
}

// =====================================================
// INICIALIZACION PUBLICA
// =====================================================

esp_err_t imu_init(void)
{
    if (s_imu_initialized) {
        return ESP_OK;
    }

    esp_err_t err = i2c_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error inicializando I2C: %s", esp_err_to_name(err));
        return err;
    }

    err = i2c_master_probe(bus_handle, MPU6050_ADDR, 100);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "MPU6050 no detectado en 0x%02X: %s", MPU6050_ADDR, esp_err_to_name(err));
        return err;
    }

    err = mpu6050_hw_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error inicializando MPU6050: %s", esp_err_to_name(err));
        return err;
    }

    s_imu_initialized = true;

    err = imu_calibrate();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error calibrando MPU6050: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

// =====================================================
// LECTURA HACIA LA ESTRUCTURA imu_t
// =====================================================

esp_err_t imu_read(imu_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_imu_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    int16_t ax, ay, az, temp, gx, gy, gz;
    esp_err_t err = mpu6050_read_raw(&ax, &ay, &az, &temp, &gx, &gy, &gz);
    if (err != ESP_OK) {
        return err;
    }

    out->aceleracion_x = (ax - offsets.ax) / ACCEL_SCALE;
    out->aceleracion_y = (ay - offsets.ay) / ACCEL_SCALE;
    out->rotacion_z    = (gz - offsets.gz) / GYRO_SCALE;

    const int64_t sample_time_us = esp_timer_get_time();
    if (s_last_sample_us > 0) {
        const float dt_s = (float)(sample_time_us - s_last_sample_us) / 1000000.0f;
        // Evita integrar un intervalo largo si la tarea se ha pausado o depurado.
        if (dt_s > 0.0f && dt_s <= 0.25f) {
            s_yaw_deg = wrap_angle_deg(s_yaw_deg + out->rotacion_z * dt_s);
        }
    }
    s_last_sample_us = sample_time_us;
    out->rumbo_z_deg = s_yaw_deg;

    return ESP_OK;
}

float imu_read_acceleration_x(void)
{
    imu_t lect = {0};
    if (imu_read(&lect) != ESP_OK) {
        return 0.0f;
    }
    return lect.aceleracion_x;
}

float imu_read_acceleration_y(void)
{
    imu_t lect = {0};
    if (imu_read(&lect) != ESP_OK) {
        return 0.0f;
    }
    return lect.aceleracion_y;
}

float imu_read_rotation_z(void)
{
    imu_t lect = {0};
    if (imu_read(&lect) != ESP_OK) {
        return 0.0f;
    }
    return lect.rotacion_z;
}

void imu_reset_yaw(void)
{
    s_yaw_deg = 0.0f;
    s_last_sample_us = esp_timer_get_time();
}
