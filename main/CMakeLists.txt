idf_component_register(
    SRCS "main.c" "espnow_link.c" "servo_control.c"
    INCLUDE_DIRS "."
    REQUIRES esp_wifi esp_event esp_netif nvs_flash esp_driver_mcpwm esp_timer
    PRIV_REQUIRES esp_driver_gpio
)
