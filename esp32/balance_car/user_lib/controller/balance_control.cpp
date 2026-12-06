#include "balance.h"
#include <math.h>

namespace balance
{
    namespace {
        constexpr float WHEEL_RADIUS_M = 0.0325f;
        float clamp(float value, float limit) { return fmaxf(-limit, fminf(limit, value)); }
    }

    /**
     * @brief 将传感器姿态和轮速转换为平衡控制观测量
     *
     * @param[in] angle_rad 原坐标系 X、Y、Z 欧拉角，坐标轴向右、向前、向上，单位 rad
     * @param[in] gyro_rad_s 原坐标系机体角速度，单位 rad/s
     * @param[in] wheel_speed_rad_s 左右轮相对车身的转速，前进为正，单位 rad/s
     *
     * @return 前、左、上坐标系下的速度、俯仰角及偏航状态
     */
    observation observe(
        const float angle_rad[3],
        const float gyro_rad_s[3],
        const float wheel_speed_rad_s[2])
    {
        const float sx = sinf(angle_rad[0]);
        const float cx = cosf(angle_rad[0]);
        const float sy = sinf(angle_rad[1]);
        const float cy = cosf(angle_rad[1]);

        const float roll = atan2f(sy, cy * cx);
        const float yaw_offset = atan2f(-sy * sx, cx);
        const float yaw = angle_rad[2] + yaw_offset;

        const float sr = sinf(roll);
        const float cr = cosf(roll);

        observation measured{};
        measured.pitch_rad = atan2f(-cy * sx, hypotf(cx, sy * sx));
        measured.pitch_rate_rad_s = -cr * gyro_rad_s[0] - sr * gyro_rad_s[2];
        measured.yaw_rad = atan2f(sinf(yaw), cosf(yaw));
        measured.yaw_rate_rad_s =
            (-sr * gyro_rad_s[0] + cr * gyro_rad_s[2]) /
            fmaxf(0.2f, cosf(measured.pitch_rad));
        measured.speed_m_s = WHEEL_RADIUS_M * cosf(yaw_offset) *
            ((wheel_speed_rad_s[0] + wheel_speed_rad_s[1]) * 0.5f - gyro_rad_s[0]);

        return measured;
    }

    // Six physical states plus position and heading error integrals.
    // Gains map directly to sum/difference current; there is no cascaded PID.
    output update(const observation &measured, const reference &target,
                  const limits &limit, state &controller, float dt_s,
                  const gains &tuning)
    {
        if(controller.first_sample)
        {
            controller.position_origin_m = measured.wheel_position_m;
            controller.first_sample = false;
        }
        controller.distance_m = measured.wheel_position_m - controller.position_origin_m;
        output out{};
        // Shape the command, never the measured feedback: avoid a current kick
        // at speed reversals while retaining the LQI disturbance response.
        const float requested_speed = clamp(target.speed_m_s, limit.speed_m_s);
        const float reference_rate = (requested_speed - controller.speed_reference_m_s) /
            (tuning.speed_reference_tau_s + dt_s);
        controller.speed_reference_m_s += dt_s * reference_rate;
        // Bounded lead improves sinusoidal tracking without differentiating
        // sensor noise or applying an impulse when the stick changes abruptly.
        out.target_speed_m_s = clamp(controller.speed_reference_m_s +
            tuning.speed_reference_lead_s * clamp(reference_rate, tuning.reference_accel_limit_m_s2), limit.speed_m_s);
        out.target_pitch_rad = tuning.pitch_trim_rad + clamp(target.pitch_bias_rad, limit.pitch_rad);
        const float position_error = controller.distance_m - target.position_m;
        const float yaw_delta = measured.yaw_rad - target.yaw_rad;
        const float yaw_error = atan2f(sinf(yaw_delta), cosf(yaw_delta));
        const float common = -(
            tuning.common[0] * position_error +
            tuning.common[1] * (measured.speed_m_s - out.target_speed_m_s) +
            tuning.common[2] * (measured.pitch_rad - out.target_pitch_rad) +
            tuning.common[3] * measured.pitch_rate_rad_s +
            tuning.common[4] * controller.position_integral);
        const float differential = -(
            tuning.differential[0] * yaw_error +
            tuning.differential[1] * (measured.yaw_rate_rad_s - target.yaw_rate_rad_s) +
            tuning.differential[2] * controller.yaw_integral);

        // Preserve balance authority when the two wheel currents share the limit.
        const float current_limit = fminf(4.0f, fabsf(limit.current_A));
        const float balance_current = clamp(0.5f * common, current_limit);
        const float yaw_limit = fmaxf(0.0f, current_limit - fabsf(balance_current));
        const float yaw_current = clamp(0.5f * differential, yaw_limit);
        const bool balance_saturated = fabsf(0.5f * common) > current_limit;
        const bool yaw_saturated = fabsf(0.5f * differential) > yaw_limit;
        out.saturated = balance_saturated || yaw_saturated;
        out.current_A[0] = balance_current - yaw_current;
        out.current_A[1] = balance_current + yaw_current;

        // Forward Euler AFTER the output matches MATLAB's discrete lqi model.
        // During saturation integrate only if the change reduces the excess current.
        const float position_increment = -dt_s * position_error;
        const float yaw_increment = -dt_s * yaw_error;
        if(!balance_saturated || common * (-tuning.common[4] * position_increment) <= 0.0f)
            controller.position_integral = clamp(controller.position_integral + position_increment, 0.3f);
        if(!yaw_saturated || differential * (-tuning.differential[2] * yaw_increment) <= 0.0f)
            controller.yaw_integral = clamp(controller.yaw_integral + yaw_increment, 0.5f);
        return out;
    }

    void advance_manual_reference(reference &target, bool &braking, float &brake_speed,
                                  const observation &measured, float distance,
                                  float speed, float turn, float dt_s)
    {
        if(speed != 0.0f) {
            target.position_m += speed * dt_s;
            braking = true;
            brake_speed = measured.speed_m_s;
        } else if(braking) {
            target.position_m = distance;
            if(fabsf(measured.speed_m_s) < 0.03f || measured.speed_m_s * brake_speed <= 0.0f)
                braking = false;
        }
        const float heading = target.yaw_rad + turn * dt_s;
        target.yaw_rad = heading - 6.28318530718f * floorf((heading + 3.14159265359f) / 6.28318530718f);
        target.speed_m_s = speed;
        target.yaw_rate_rad_s = turn;
    }
}
