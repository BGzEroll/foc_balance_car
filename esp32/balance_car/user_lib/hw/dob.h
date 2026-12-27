#pragma once
namespace dob
{
    struct Parameters
    {
        float gain, limit_A;                   // 固定补偿比例和每轮补偿幅度
        float quiet_hz, moving_hz, transition; // 只调度观测极点，过渡速度为 rad/s
        float b0;                              // 轮组标称角加速度增益 (rad/s²)/A
    };
#ifdef FOC_BENCH
    // 仅在无激励时切换，台架默认仍为纯 Iq。
    inline Parameters params{0, .24f, 25, 65, .5f, 440};
#else
    // 两轮同参。纯 DIRECT_IQ 也用此观测器，但不叠加目标电流。
    inline constexpr Parameters params{.65f, .24f, 25, 65, .5f, 440};
#endif
} // namespace dob
