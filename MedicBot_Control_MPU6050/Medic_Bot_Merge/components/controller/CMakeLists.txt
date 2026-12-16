idf_component_register(
    SRCS "motor_controller.c" "sensor_controller.c"
    INCLUDE_DIRS "include" "."
    REQUIRES driver_motor sensors
    PRIV_REQUIRES log esp_timer
)
