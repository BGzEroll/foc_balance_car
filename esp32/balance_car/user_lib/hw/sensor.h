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

        float quaternion[4] = {1,0,0,0};
        float gyro[3] = {}; // DMP calibrated body angular velocity, rad/s.
        float angle[3] = {};
        float quaternion_norm = 1;
        uint32_t sequence = 0;
        uint32_t fifo_resets = 0;
        uint32_t bad_packets = 0;
        uint32_t empty_reads = 0;
        uint32_t dropped_packets = 0;
        uint16_t fifo_bytes = 0;
    };

    struct package
    {
        encoder_data left_encoder;
        encoder_data right_encoder;
        imu_data imu;
    };

    bool init();
    void use_retained_pointer(bool enabled);
    void poll(uint32_t notifications, bool allow_recovery = true);
    // 仅供 sensor 所属任务调用。
    void set_motor_current(uint32_t index, float encoder_signed_iq_A);
    float disturbance_current(uint32_t index);
    void get_encoders(encoder_data (&encoders)[2]);
    bool wait_for_imu();
    bool get_package(package &snapshot);
    bool update_attitude(package &snapshot);
    void reset_attitude();
}

#endif
