#pragma once
namespace dob
{
    // 固定比例补偿，共用机械加速度增益 (rad/s²)/A；只调度观测极点。
    constexpr float gain = 0.65f;
    constexpr float limit_a = 0.24f;
    constexpr float quiet_hz = 25.0f;
    constexpr float moving_hz = 65.0f;
    constexpr float transition_rad_s = 0.5f;
    constexpr float b0 = 440.0f;
} // namespace dob
