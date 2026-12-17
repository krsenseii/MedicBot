idf_component_register(
    SRCS "infrared.c" "distance.c" "weight_sensor.c" "imu.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES driver ultrasonic esp_adc esp_timer i2cdev mpu6050
)
