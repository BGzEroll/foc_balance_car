#pragma once
#include <stdint.h>
namespace cable
{
    struct sample
    {
        float pitch, rate, roll, gyro, yaw, yr, x, v, wl, wr, iq_l, iq_r, comp_l, comp_r, volt;
    };
    struct memory
    {
        float h[64]{}, last[2]{}, u[2]{}, anchor[2]{}, history[80][2]{};
        int32_t still[2]{}, tick = 0;
        float speeds[16]{}, sum = 0, stick = 0, motion = 0;
    };
    void observe(memory&, const sample&, float, float, float*, int32_t, int32_t, int32_t);
    void predict(const float*, int32_t, const float*, float*, float*, bool = true, bool = true);
} // namespace cable
