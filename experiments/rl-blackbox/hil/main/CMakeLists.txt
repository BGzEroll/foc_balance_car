if(BALANCE_SHADOW)
    set(FW "${CMAKE_CURRENT_SOURCE_DIR}/../../../../esp32/balance_car/user_lib")
    idf_component_register(SRCS "shadow.cpp" "${FW}/hw/sensor.cpp"
        "${FW}/controller/balance_control.cpp" "${FW}/sys_time.cpp"
        INCLUDE_DIRS "." "${FW}" "${FW}/hw" "${FW}/controller"
        REQUIRES esp_driver_uart esp_driver_i2c esp_timer)
else()
    idf_component_register(SRCS "hil.c" INCLUDE_DIRS "." REQUIRES esp_driver_uart esp_driver_i2c esp_hw_support esp_timer)
endif()
