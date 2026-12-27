#pragma once
#include <stdint.h>
namespace scratch
{
    constexpr int32_t inputs = 16;
    struct observation
    {
        float pitch, rate, roll, gyro, yaw, yr, x, v, wl, wr, iq_l, iq_r, dist_l, dist_r, volt;
    };
    struct memory
    {
        float h[128]{}, last[2]{}, anchor = 0, heading = 0;
        bool init = false, moving = false;
    };
    void observe(memory&, const observation&, float, float, float*, int32_t);
    void predict(const float*, int32_t, int32_t, bool, const float*, float*, float*);
} // namespace scratch
