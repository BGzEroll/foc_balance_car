#pragma once

namespace policy
{
    struct observation
    {
        float pitch_rad;
        float pitch_rate_rad_s;
        float imu_y_rad;
        float gyro_y_rad_s;
        float yaw_rad;
        float yaw_rate_rad_s;
        float position_m;
        float speed_m_s;
        float wheel_rad_s[2];
        float iq_a[2];
        float request_a[2];
        float compensation_a[2];
        float bus_v;
        float forward_m_s;
        float turn_rad_s;
    };

    struct current
    {
        float left_a;
        float right_a;
    };

    void reset();
    current update(const observation &input);
} // namespace policy
