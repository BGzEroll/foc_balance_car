#pragma once
#include <math.h>
#include "dob.h"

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
            const auto &p=dob::params;
            const float moving = fminf(fabsf(speed_rad_s) / p.transition, 1.0f);
            return 6.28318530718f*(p.quiet_hz+(p.moving_hz-p.quiet_hz)*moving);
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
