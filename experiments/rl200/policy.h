#pragma once
#include <math.h>
#include <stdint.h>

namespace policy
{
    constexpr float dt = .005f;
    struct state
    {
        float pitch, rate, roll, roll_rate, yaw, yaw_rate, x, v, wl, wr, iq_l, iq_r, dist_l, dist_r, volt;
    };
    struct memory
    {
        bool initialized = false, brake = false;
        float x = 0, yaw = 0, last[2]{}, brake_v = 0;
        void observe(const state& s, float forward, float turn, int32_t dim, float* o)
        {
            if(!initialized)
            {
                initialized = true;
                x = s.x;
                yaw = s.yaw;
            }
            if(forward != 0.f)
            {
                x += dt * forward;
                brake = true;
                brake_v = s.v;
            }
            else if(brake)
            {
                x = s.x;
                if(fabsf(s.v) < .03f || s.v * brake_v <= 0.f)
                {
                    brake = false;
                }
            }
            yaw += dt * turn;
            o[0] = 5 * sinf(s.pitch);
            o[1] = -5 * sinf(s.roll) * cosf(s.pitch);
            o[2] = cosf(s.roll) * cosf(s.pitch);
            o[3] = s.rate * .5f;
            o[4] = s.roll_rate * .5f;
            o[5] = s.yaw_rate * .5f;
            float dx = (x - s.x) * 4, dy = yaw - s.yaw;
            if(dim == 19)
            {
                o[6] = s.v / .30f;
                o[7] = (s.wr - s.wl) * .08f;
                o[8] = dx;
                o[9] = sinf(dy);
                o[10] = cosf(dy);
                o[11] = forward / .40f;
                o[12] = turn / 1.6f;
                o[13] = s.iq_l * .25f;
                o[14] = s.iq_r * .25f;
                o[15] = last[0] * .25f;
                o[16] = last[1] * .25f;
                o[17] = (s.volt - 7.5f) / 1.5f;
                o[18] = (s.v - forward) / .40f;
            }
            else
            {
                o[6] = s.wl * .08f;
                o[7] = s.wr * .08f;
                o[8] = forward / .4f;
                o[9] = turn / 1.6f;
                o[10] = dx;
                o[11] = sinf(dy);
                o[12] = cosf(dy);
                o[13] = last[0] * .25f;
                o[14] = last[1] * .25f;
                if(dim == 20)
                {
                    o[15] = s.iq_l * .25f;
                    o[16] = s.iq_r * .25f;
                    o[17] = s.dist_l * .25f;
                    o[18] = s.dist_r * .25f;
                    o[19] = (s.volt - 7.5f) / 1.5f;
                }
            }
            for(int32_t i = 0; i < dim; i++)
            {
                o[i] = fminf(5, fmaxf(-5, o[i]));
            }
        }
    };

    inline bool even(int32_t i, int32_t d)
    {
        return i == 1 || i == 2 || i == 4 || (d == 19 ? (i == 10 || i == 17) : (i == 12 || i == 19));
    }
    inline void forward(const float* p, int32_t d, int32_t w, const float* obs, float* out)
    {
        float a[128], b[128];
        const float* x = obs;
        for(int32_t k = 0; k < 3; ++k)
        {
            const int32_t n = k == 2 ? 2 : w;
            float* y = k == 0 ? a : k == 1 ? b : out;
            const float* bias = p + n * d;
            for(int32_t j = 0; j < n; ++j)
            {
                float t = 0;
                for(int32_t i = 0; i < d; i++)
                {
                    t += p[i] * x[i];
                }
                t += bias[j];
                p += d;
                y[j] = k == 2 ? t : t / (1.f + expf(-t));
            }
            p += n;
            d = w;
            x = y;
        }
    }
    inline void act(const float* p, int32_t d, int32_t w, bool symmetry, bool differential, const float* obs,
                    float* out, const float* noise = nullptr)
    {
        forward(p, d, w, obs, out);
        if(symmetry)
        {
            float flipped[20], other[2];
            for(int32_t i = 0; i < d; ++i)
            {
                flipped[i] = even(i, d) ? obs[i] : -obs[i];
            }
            forward(p, d, w, flipped, other);
            for(int32_t j = 0; j < 2; ++j)
            {
                out[j] = .5f * (out[j] - other[j]);
            }
        }
        if(differential)
        {
            float u = out[0], v = out[1];
            out[0] = u - v;
            out[1] = u + v;
        }
        for(int32_t j = 0; j < 2; ++j)
        {
            out[j] = 4.f * tanhf(noise ? out[j] + noise[j] : out[j]);
        }
    }
} // namespace policy
