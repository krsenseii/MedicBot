idf_component_register(
    SRCS "controller.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES driver_motor ultrasonic infrared weight_sensor
)