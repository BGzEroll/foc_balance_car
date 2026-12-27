idf_component_register(
    SRCS
        "main.c"
        "../user_lib/app.cpp"
        "../user_lib/console.cpp"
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
        esp_driver_gptimer
        esp_driver_mcpwm
        esp_timer
        esp_app_format
        esp_adc
)

option(FOC_BENCH "台架激励与时序采集" OFF)
option(DIRECT_IQ "直接双轮电流命令，替代 LQI" OFF)
if(FOC_BENCH)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE FOC_BENCH)
endif()
if(DIRECT_IQ OR FOC_BENCH)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE DIRECT_IQ)
    target_sources(${COMPONENT_LIB} PRIVATE "../user_lib/servo.cpp")
endif()
if(FOC_BENCH AND FOC_CHARACTERIZE)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE FOC_CHARACTERIZE)
endif()
