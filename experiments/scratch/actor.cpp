#include "actor.h"
#include <math.h>
#include <cstring>
namespace scratch
{
    namespace
    {
        float squash(float x)
        {
            return fmaxf(-5.f, fminf(x, 5.f));
        }
        float sigmoid(float x)
        {
            return 1.f / (1.f + expf(-x));
        }
        inline float dot(const float* x, const float* w, int n)
        {
            float a = 0;
            for(int i = 0; i < n; i++)
            {
                a += x[i] * w[i];
            }
            return a;
        }
        void one(const float* weights, int h, int w, const float* x, float* state, float* result)
        {
            float layer[64], z[64];
            auto p = weights;
            // 无偏置输入投影和可学习的线性直连。
            for(int i = 0; i < 2; i++)
            {
                result[i] = dot(x, p + i * inputs, inputs);
            }
            p += 2 * inputs;
            for(int i = 0; i < w; i++)
            {
                layer[i] = tanhf(dot(x, p + i * inputs, inputs));
            }
            p += w * inputs;
            if(h)
            {
                const float* u = p + 3 * h * inputs;
                const float* b = u + 3 * h * h;
                for(int j = 0; j < h; j++)
                {
                    float g[3];
                    for(int k = 0; k < 3; k++)
                    {
                        int i = j + k * h;
                        float v = dot(state, u + i * h, h) + b[3 * h + i];
                        float f = dot(x, p + i * inputs, inputs) + b[i];
                        g[k] = k == 2 ? tanhf(f + g[0] * v) : sigmoid(f + v);
                    }
                    z[j] = g[2] + g[1] * (state[j] - g[2]);
                }
                memcpy(state, z, h * sizeof(float));
                p = b + 6 * h;
            }
            else
            {
                for(int j = 0; j < w; j++)
                {
                    z[j] = tanhf(dot(layer, p + j * w, w));
                }
                p += w * w;
            }
            for(int j = 0; j < 2; j++)
            {
                result[j] += dot(layer, p, w);
                p += w;
                int n = h ? h : w;
                result[j] += dot(z, p, n);
                p += n;
            }
        }
    } // namespace
    /** @brief 用当前状态与指令更新参考，生成可部署的因果输入。 */
    void observe(memory& m, const observation& s, float forward, float turn, float* x, int32_t mode)
    {
        if(!m.init)
        {
            m.anchor = s.x;
            m.heading = s.yaw;
            m.init = true;
        }
        if(mode >= 4)
        {
            const bool moving = forward != 0;
            if(moving != m.moving)
            {
                m.anchor = s.x;
            }
            m.anchor += .005f * forward;
            m.moving = moving;
        }
        else if(mode == 1)
        {
            m.anchor += .005f * forward;
        }
        else if(forward != 0)
        {
            m.anchor = s.x;
        }
        m.heading += .005f * turn;
        float f[] = {10 * sinf(s.pitch),
                     .8f * s.rate,
                     3 * s.v,
                     3 * forward,
                     6 * (m.anchor - s.x),
                     .65f * s.yr,
                     .65f * turn,
                     2 * sinf(m.heading - s.yaw),
                     .04f * (s.wr - s.wl),
                     .125f * (s.iq_l + s.iq_r),
                     .125f * (s.iq_r - s.iq_l),
                     .125f * (m.last[0] + m.last[1]),
                     .125f * (m.last[1] - m.last[0]),
                     .5f * (s.dist_l + s.dist_r),
                     .5f * (s.dist_r - s.dist_l),
                     (s.volt - 7.6f) * .4f};
        if(mode == 3)
        {
            f[3] = asinhf(13.f * forward);
        }
        if(mode >= 4)
        {
            f[3] = asinhf(7 * forward);
            // 加强观测中毫米级停车偏移的分辨率，大位移时仍保留符号与变化。
            if(mode == 5 && !m.moving)
            {
                f[4] = asinhf(54 * (m.anchor - s.x));
            }
            if(mode == 6 && !m.moving)
            {
                f[4] = tanhf(40 * (m.anchor - s.x));
            }
            if(m.moving)
            {
                f[4] = 23 * (m.anchor - s.x);
            }
        }
        if(mode == 2)
        {
            f[4] = 0;
            f[7] = 0;
        }
        for(int j = 0; j < inputs; j++)
        {
            x[j] = squash(f[j]);
        }
    }
    /** @brief 计算共模与差模的未压缩输出，并更新循环状态。 */
    void predict(const float* p, int32_t h, int32_t w, bool mirror, const float* x, float* state, float* y)
    {
        one(p, h, w, x, state, y);
        if(mirror)
        {
            float flipped[inputs], other[2];
            for(int i = 0; i < inputs; i++)
            {
                flipped[i] = i == 15 ? x[i] : -x[i];
            }
            one(p, h, w, flipped, state + h, other);
            for(int j = 0; j < 2; j++)
            {
                y[j] = .5f * (y[j] - other[j]);
            }
        }
    }
} // namespace scratch
