#pragma once
#include <stdint.h>

namespace sensor
{
    constexpr uint32_t imu_period_us = 5000;
    constexpr uint32_t encoder_timeout_us = 1500;

    struct encoder_data
    {
        uint64_t timestamp_us = 0;

        float angle_rad = 0.0f;
        float single_turn_rad = 0.0f;
        float speed_rad_s = 0.0f;
    };

    struct imu_data
    {
        uint64_t timestamp_us = 0;

        float acc[3] = {};   // g，轴向依次为右、前、上
        float gyro[3] = {};  // rad/s
        float angle[3] = {}; // XYZ 欧拉角，rad，由姿态估计写入
    };

    struct package
    {
        encoder_data left_encoder;
        encoder_data right_encoder;
        imu_data imu;
    };

    bool init();
    void poll(bool allow_recovery);
    // 仅供 sensor 所属任务调用。
    void set_motor_current(uint8_t index, float encoder_signed_iq_a);
    float disturbance_current(uint8_t index);
    void get_encoders(encoder_data (&encoders)[2]);
    void wait_for_imu();
    bool get_package(package &snapshot);
    void reset_attitude();
    bool update_attitude(imu_data &imu, const float wheel_angle_rad[2], bool grounded);
} // namespace sensor
