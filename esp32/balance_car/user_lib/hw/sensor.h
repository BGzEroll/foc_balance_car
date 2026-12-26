#ifndef SENSOR_H
#define SENSOR_H

#include <stdint.h>

namespace sensor
{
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

        float temperature = 0.0f;

        float acc[3] = {};
        float gyro[3] = {};
        float angle[3] = {};
    };

    struct package
    {
        encoder_data left_encoder;
        encoder_data right_encoder;
        imu_data imu;
    };

#ifndef IMU_HZ
#define IMU_HZ 200
#endif
#ifdef FOC_BENCH
    inline int imu_period_us = 1000000 / IMU_HZ;
    inline unsigned setting = 0;
#else
    constexpr int imu_period_us = 1000000 / IMU_HZ;
#endif
    bool init();
    void use_retained_pointer(bool enabled);
    void poll(uint32_t notifications, bool allow_recovery = true);
    // 仅供 sensor 所属任务调用。
    void set_motor_current(uint32_t index, float encoder_signed_iq_A);
    float disturbance_current(uint32_t index);
    void get_encoders(encoder_data (&encoders)[2]);
    bool wait_for_imu();
    bool get_package(package &snapshot);
    bool update_attitude(
        package &snapshot,
        const float wheel_angle_rad[2],
        bool grounded,
        bool allow_yaw_learning);
    void reset_attitude();
}

#endif
