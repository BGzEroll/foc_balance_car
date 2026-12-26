#pragma once
#include <math.h>
#include <cstdio>
#include <cstdint>
namespace foc
{
    void probe_wave(float, float &, float &);
}
namespace current_probe
{
    constexpr unsigned frequencies[] = {25, 100, 200, 300, 370, 400, 440, 500, 650};
    constexpr unsigned tones = sizeof(frequencies) / sizeof(frequencies[0]);
    struct Fit
    {
        unsigned n = 0;
        float s = 0, c = 0, ss = 0, cc = 0, sc = 0, y = 0, ys = 0, yc = 0, u = 0, us = 0, uc = 0;
    };
    inline Fit fits[2][tones];
    inline unsigned sample_slot[2] = {tones, tones};
    inline float sample_sin[2] = {}, sample_cos[2] = {};
    inline unsigned axis = 0, began = 0;
    inline float d_scale[2] = {1.4f, 1.4f}, q_scale[2] = {1.4f, 1.4f};
    inline uint32_t active = 0;

    constexpr float amplitude = .22f;
    inline void start(unsigned requested_axis, unsigned now)
    {
        if(__atomic_load_n(&active, __ATOMIC_ACQUIRE))
            return;
        for(auto &motor : fits)
        {
            for(auto &fit : motor)
                fit = {};
        }
        axis = requested_axis;
        began = now;
        __atomic_store_n(&active, 1U, __ATOMIC_RELEASE);
    }
    inline float sample(unsigned motor, unsigned now, float raw_d, float raw_q)
    {
        sample_slot[motor] = tones;
        if(!__atomic_load_n(&active, __ATOMIC_RELAXED))
            return 0;
        unsigned elapsed = now - began, tone = elapsed / 500000U;
        if(tone >= tones)
            return 0;
        unsigned local = elapsed % 500000U;
        float sn, cs;
        foc::probe_wave(frequencies[tone] * (local * 1.e-6f), sn, cs);
        if(local >= 80000)
        {
            sample_slot[motor] = tone;
            sample_sin[motor] = sn;
            sample_cos[motor] = cs;
            auto &f = fits[motor][tone];
            float y = axis == 0 ? raw_d : raw_q;
            ++f.n;
            f.s += sn;
            f.c += cs;
            f.ss += sn * sn;
            f.cc += cs * cs;
            f.sc += sn * cs;
            f.y += y;
            f.ys += y * sn;
            f.yc += y * cs;
        }
        return amplitude * sn;
    }
    // Measure the actual PI input, including the balance loop and disturbance compensation.
    inline void reference(unsigned motor, float target_d, float target_q)
    {
        unsigned k = sample_slot[motor];
        if(k >= tones)
            return;
        auto &f = fits[motor][k];
        float u = axis == 0 ? target_d : target_q;
        f.u += u;
        f.us += u * sample_sin[motor];
        f.uc += u * sample_cos[motor];
    }
    inline void report(unsigned now)
    {
        if(!__atomic_load_n(&active, __ATOMIC_ACQUIRE) || now - began < tones * 500000U + 100000U)
            return;
        __atomic_store_n(&active, 0U, __ATOMIC_RELEASE);
        for(unsigned i = 0; i < 2; ++i)
            for(unsigned k = 0; k < tones; ++k)
            {
                const auto &f = fits[i][k];
                printf("CURRENT %u %u %u %u %.6g %.6g %.6g %.6g %.6g %.6g %.6g %.6g %.6g %.6g %.6g\n", axis,
                       i, frequencies[k], f.n, f.s, f.c, f.ss, f.cc, f.sc, f.y, f.ys, f.yc, f.u, f.us, f.uc);
            }
        puts("CURRENT_END");
    }
} // namespace current_probe
