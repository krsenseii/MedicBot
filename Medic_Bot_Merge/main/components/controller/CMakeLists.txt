idf_component_register(
    SRCS "motor_controller.c" "sensor_controller.c" "iot_controller.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES driver_motor esp_log esp_timer mqtt_client
)