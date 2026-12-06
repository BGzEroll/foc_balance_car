#ifndef BALANCE_H
#define BALANCE_H

#include <stdint.h>
#include "lqi_gains.h"

namespace balance
{
    struct observation
    {
        float speed_m_s = 0.0f;
        float pitch_rad = 0.0f;
        float pitch_rate_rad_s = 0.0f;
        float yaw_rad = 0.0f;
        float yaw_rate_rad_s = 0.0f;
        float wheel_position_m = 0.0f;
    };

    struct reference
    {
        float position_m = 0.0f;
        float speed_m_s = 0.0f;
        float yaw_rad = 0.0f;
        float yaw_rate_rad_s = 0.0f;
        float pitch_bias_rad = 0.0f;
    };

    struct limits
    {
        float current_A = 4.0f;
        float speed_m_s = 0.35f;
        float pitch_rad = 0.4363323130f;
    };

    struct state
    {
        float distance_m = 0.0f;
        float position_origin_m = 0.0f;

        float position_integral = 0.0f; // integral(reference - measured), m*s
        float yaw_integral = 0.0f;
        float speed_reference_m_s = 0.0f;

        bool first_sample = true;
    };

    struct output
    {
        float current_A[2] = {};

        float target_speed_m_s = 0.0f;
        float target_pitch_rad = 0.0f;

        bool saturated = false;
    };

    struct status
    {
        uint64_t sample_us = 0;
        uint64_t imu_us = 0;
        uint32_t dt_us = 0;
        uint32_t calculate_us = 0;

        bool active = false;
        bool recovering = false;
        observation measured{};
        state controller{};
        output command{};
    };

    observation observe(
        const float angle_rad[3],
        const float gyro_rad_s[3],
        const float wheel_speed_rad_s[2]);
    output update(
        const observation &measured,
        const reference &target,
        const limits &limit,
        state &controller,
        float dt_s,
        const gains &tuning = gains{});
    bool init(bool enable_output = false);
    void advance_manual_reference(reference &target, bool &braking, float &brake_speed,
                                  const observation &measured, float distance,
                                  float speed, float turn, float dt_s);
    bool start(bool from_support = false);
    bool jog(float forward_A, float yaw_A, uint32_t duration_ms);
    void stop();
    bool set_reference(const reference &target);
    void set_gains(const gains &tuning);
    void get_status(status &snapshot);
}

#endif
