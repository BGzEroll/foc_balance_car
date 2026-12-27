idf_component_register(
    SRCS "main.cpp" "motor.cpp" "sensor.cpp" "balance.cpp" "attitude.cpp" "gamepad.cpp"
    INCLUDE_DIRS "."
    LDFRAGMENTS "realtime.lf"
    PRIV_REQUIRES bt nvs_flash esp_driver_gpio esp_driver_i2c esp_driver_gptimer
                  esp_driver_mcpwm esp_timer esp_adc
)
