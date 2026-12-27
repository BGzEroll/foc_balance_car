#include "drive.h"
#include <math.h>
#include <cstring>
namespace cable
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
        void one(const float* weights, int inputs, bool direct, const float* x, float* state, float* result)
        {
            constexpr int h = 32, w = 32;
            float layer[64], z[64];
            auto p = weights;
            // 无偏置输入投影和可学习的线性直连。
            for(int i = 0; i < 2; i++)
            {
                result[i] = direct ? dot(x, p + i * inputs, inputs) : 0;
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
    /** @brief 使用本拍姿态及发布前的电机快照生成因果观测，两个命令轴独立捕获。 */
    void observe(memory& m, const sample& s, float v, float w, float* x, int32_t n, int32_t reference,
                 int32_t encoding)
    {
        const float sp = sinf(s.pitch), cp = cosf(s.pitch);
        const float sy = sinf(s.roll), cx = sqrtf(fmaxf(0.f, cp * cp - sy * sy));
        const float sr = sy / fmaxf(.2f, cp), cr = cx / fmaxf(.2f, cp);
        // 原加速度计静态向上方向在前、左、上机体系的分量。
        float a[] = {-10 * sp,
                     sy,
                     cx,
                     .8f * s.gyro,
                     .8f * (cr * s.rate + sr * cp * s.yr),
                     .65f * (cr * cp * s.yr - sr * s.rate),
                     .04f * s.wl,
                     .04f * s.wr,
                     3 * s.v,
                     asinhf(7 * v),
                     .65f * w,
                     asinhf(7 * m.u[0]),
                     .65f * m.u[1],
                     .25f * s.iq_l,
                     .25f * s.iq_r,
                     .25f * m.last[0],
                     .25f * m.last[1],
                     2 * s.comp_l,
                     2 * s.comp_r,
                     .4f * (s.volt - 7.6f)};
        for(int i = 0; i < 20; i++)
        {
            x[i] = squash(a[i]);
        }
        const float dv = s.v - m.speeds[m.tick % 16];
        m.speeds[m.tick % 16] = s.v;
        // 上拍纵向通道采用另一非线性尺度，保持当前手柄指令及实际死区不变。
        if(encoding == 1)
        {
            x[11] = asinhf(55 * m.u[0]) / 3.f;
        }
        if(encoding == 2)
        {
            x[11] = asinhf(95 * m.u[0]) / 3.55f;
        }
        if(encoding == 3)
        {
            x[11] = 4 * m.u[0];
        }
        if(encoding == 4)
        {
            x[9] = 4 * v;
        }
        if(encoding >= 5)
        {
            // 有杆时的乘性交互通道。零杆时新增列为零，原有记忆和位置捕获保持不变。
            const float gate = encoding >= 7 ? tanhf(32 * fabsf(v)) : tanhf(7 * fabsf(v));
            x[22] = 4 * v;
            x[23] = tanhf(40 * v);
            if(encoding >= 7)
            {
                m.sum += (encoding >= 11 ? .004f : encoding == 10 ? .0025f : .008f) * (x[0] - m.sum);
                x[24] = (encoding == 7 ? v * v / .36f : fabsf(v) / .6f) * x[8];
                if(encoding >= 12)
                {
                    m.motion += .005f * (x[8] - m.motion);
                    x[24] = fabsf(v) / .6f * m.motion;
                }
                x[25] = gate * m.sum;
                if(encoding >= 9)
                {
                    x[26] = tanhf((encoding == 13 ? 24 : 9) * v);
                    x[27] = (encoding == 13 ? tanhf(78 * fabsf(v)) : gate) * m.stick;
                    m.stick += (encoding == 13 ? .007f : encoding == 11 ? .009f : .016f) * (x[26] - m.stick);
                }
            }
            else if(encoding == 5)
            {
                x[24] = gate * x[8];
                x[25] = gate * x[0];
            }
            else
            {
                // 现有 80 拍缓存保存历史杆量和轮程。两列独立投影，当前指令直接进入网络。
                float* old = m.history[m.tick % 80];
                m.sum += v - old[0];
                x[24] = gate * (.05f * m.sum);
                x[25] = m.tick < 80 ? 0 : gate * squash(10 * (s.x - old[1]));
                old[0] = v;
                old[1] = s.x;
            }
        }
        m.u[0] = v;
        m.u[1] = w;
        if(n == 20)
        {
            ++m.tick;
            return;
        }
        const float pose[] = {s.x, s.yaw};
        for(int i = 0; i < 2; i++)
        {
            bool settled = i ? fabsf(s.yr) < .14f : (fabsf(s.v) < .055f && fabsf(s.rate) < .28f);
            // 持续受拉时也允许在慢速且变化小、车身已收稳后捕获一次。
            if(i == 0 && reference == 3 && m.tick >= 16 && fabsf(s.v) < .20f && fabsf(dv) < .032f &&
               fabsf(s.rate) < .32f)
            {
                settled = true;
            }
            if(m.u[i] != 0 || reference == 0)
            {
                m.still[i] = 0;
            }
            else if(m.still[i] < 10)
            {
                if(reference == 1)
                {
                    m.still[i] = 10;
                }
                else
                {
                    m.still[i] = settled ? m.still[i] + 1 : 0;
                }
                if(m.still[i] == 10)
                {
                    m.anchor[i] = pose[i];
                }
            }
            float e = m.still[i] == 10 ? m.anchor[i] - pose[i] : 0;
            x[20 + i] = squash(i ? 2 * sinf(e) : 22 * e);
            if(n == 26 && encoding < 5)
            {
                for(int k = 0; k < 2; k++)
                {
                    int d = k ? 80 : 16;
                    float delta = pose[i] - m.history[(m.tick + 80 - d) % 80][i];
                    x[22 + 2 * k + i] =
                        m.tick < d ? 0
                                   : squash(i ? (k ? 1.5f : 6.f) * sinf(delta) : (k ? 8.f : 32.f) * delta);
                }
                m.history[m.tick % 80][i] = pose[i];
            }
        }
        ++m.tick;
    }
    /** @brief 同一组权重计算原输入和反射输入，返回双轮组合前的共模和差模。 */
    void predict(const float* p, int32_t n, const float* x, float* state, float* y, bool mirror, bool direct)
    {
        one(p, n, direct, x, state, y);
        if(!mirror)
        {
            return;
        }
        float flipped[28], other[2];
        for(int j = 0; j < n; j++)
        {
            flipped[j] = (j == 2 || j == 19) ? x[j] : -x[j];
        }
        one(p, n, direct, flipped, state + 32, other);
        for(int j = 0; j < 2; j++)
        {
            y[j] = .5f * (y[j] - other[j]);
        }
    }
} // namespace cable
