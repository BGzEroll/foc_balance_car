#pragma once
#include <stdint.h>
#include "hal/adc_types.h"
#include "hal/gpio_types.h"

namespace board
{
    constexpr gpio_num_t drive_enable = GPIO_NUM_7;
    // 左右轮分别占 MCPWM 0、1，各组三相按 A/B/C 排列。
    constexpr int32_t pwm_pins[] = {35, 34, 33, 12, 11, 10};
    constexpr adc_channel_t bus_channel = ADC_CHANNEL_0;
    constexpr adc_channel_t adc_channels[] = {ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3, ADC_CHANNEL_4,
                                              bus_channel};
    constexpr uint8_t left_port = 0, right_port = 1;
    constexpr gpio_num_t left_sda = GPIO_NUM_37, left_scl = GPIO_NUM_36;
    constexpr gpio_num_t right_sda = GPIO_NUM_8, right_scl = GPIO_NUM_9;
    constexpr uint32_t i2c_hz = 400000;
    constexpr uint8_t encoder_address = 0x36, imu_address = 0x68;
    constexpr float pole_pairs = 7.0f;
    constexpr float wheel_radius_m = 0.0325f;
    constexpr float track_m = 0.1325364f;
    constexpr float forward_sign[] = {-1.0f, 1.0f};
    // NimBLE 按低字节在前保存蓝牙地址。
    constexpr uint8_t gamepad_address[] = {0x76, 0x99, 0x01, 0x58, 0x0B, 0xFC};
} // namespace board
