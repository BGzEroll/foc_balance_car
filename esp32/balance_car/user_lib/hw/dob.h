#pragma once
namespace dob
{
    struct Parameters
    {
        float gain, limit_A, quiet_hz, moving_hz, transition, b0;
    };
#ifdef FOC_BENCH
    // 仅在无激励时切换，台架默认仍为纯 Iq。
    inline Parameters params{0,.35f,35,55,.5f,440};
#else
    inline constexpr Parameters params{.25f,.35f,35,55,.5f,440};
#endif
}
