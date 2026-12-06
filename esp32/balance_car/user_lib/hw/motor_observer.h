#pragma once
#include <math.h>

namespace motor_observer
{
    struct state
    {
        float angle_error_rad = 0.0f;
        float speed_rad_s = 0.0f;
        float disturbance_rad_s2 = 0.0f;

        float tracking_bandwidth_rad_s() const
        {
            // Quiet at rest; recover the measured dynamic response by 0.5 rad/s.
            // Continuous scheduling keeps the observer states intact at reversals.
            constexpr float QUIET_RAD_S = 219.911486f; // 35 Hz poles
            constexpr float MOVING_RAD_S = 345.575192f; // 55 Hz poles
            const float moving = fminf(fabsf(speed_rad_s) / 0.5f, 1.0f);
            return QUIET_RAD_S + (MOVING_RAD_S - QUIET_RAD_S) * moving;
        }

        void update(float delta_rad, float dt, float acceleration_rad_s2, float bandwidth_rad_s)
        {
            const float acceleration = acceleration_rad_s2 + disturbance_rad_s2;
            const float predicted_delta = (speed_rad_s + 0.5f * dt * acceleration) * dt;
            const float residual = angle_error_rad + delta_rad - predicted_delta;

            // 三个离散观测器极点均为 pole。角度误差按编码器增量更新。
            const float pole = 1.0f / (1.0f + bandwidth_rad_s * dt);
            const float step = 1.0f - pole;
            angle_error_rad = pole * pole * pole * residual;
            speed_rad_s += acceleration * dt +
                (1.5f * step * step * (1.0f + pole) / dt) * residual;
            disturbance_rad_s2 += (step * step * step / (dt * dt)) * residual;
        }
    };
}
