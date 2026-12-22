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
        esp_driver_mcpwm
        esp_timer
        esp_adc
)

option(BALANCE_EXPERIMENT_ACTOR "Select the experimental raw-command Iq Actor" OFF)
if(BALANCE_EXPERIMENT_ACTOR)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE BALANCE_EXPERIMENT_ACTOR=1)
    target_include_directories(${COMPONENT_LIB} PRIVATE
        "${CMAKE_CURRENT_SOURCE_DIR}/../../../experiments/rl-blackbox/hil/main")
endif()
