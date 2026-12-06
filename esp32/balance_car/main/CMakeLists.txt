if(CONFIG_BALANCE_DIAGNOSTICS)
    set(BALANCE_CONSOLE "../user_lib/console.cpp")
else()
    set(BALANCE_CONSOLE "../user_lib/console_runtime.cpp")
endif()

idf_component_register(
    SRCS
        "main.c"
        "../user_lib/app.cpp"
        ${BALANCE_CONSOLE}
        "../user_lib/controller/balance.cpp"
        "../user_lib/controller/balance_control.cpp"
        "../user_lib/hw/sensor.cpp"
        "../user_lib/hw/motor.cpp"
        "../user_lib/hw/gamepad.cpp"
        "../user_lib/sys_time.cpp"
    INCLUDE_DIRS
        "."
        "../user_lib"
        "../user_lib/hw"
    LDFRAGMENTS
        "../user_lib/hw/motor.lf"
    PRIV_REQUIRES
        bt
        nvs_flash
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_mcpwm
        esp_timer
        esp_adc
)
