#include "policy.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace
{
    namespace weights
    {
#include "policy_weights.inc"
    }

    struct history
    {
        float hidden[2][32];
        float command[2];
        float anchor[2];
        int32_t still[2];
        uint32_t tick;
        float speeds[16];
        float pitch;
        float motion;
        float stick;
    };

    history state{};

    float squash(float x)
    {
        return fmaxf(-5.f, fminf(x, 5.f));
    }

    // 两轴独立捕获。松杆只启动本轴计数，参考一旦建立便不再跟随扰动移动。
    void capture(const policy::observation &s, float *x)
    {
        const float dv = s.speed_m_s - state.speeds[state.tick % 16];
        state.speeds[state.tick % 16] = s.speed_m_s;
        state.command[0] = s.forward_m_s;
        state.command[1] = s.turn_rad_s;
        const float pose[] = {s.position_m, s.yaw_rad};
        const bool settled[] = {(fabsf(s.speed_m_s) < .055f && fabsf(s.pitch_rate_rad_s) < .28f) ||
                                    (state.tick >= 16 && fabsf(s.speed_m_s) < .20f && fabsf(dv) < .032f &&
                                     fabsf(s.pitch_rate_rad_s) < .32f),
                                fabsf(s.yaw_rate_rad_s) < .14f};
        for(uint8_t i = 0; i < 2; ++i)
        {
            if(state.command[i] != 0)
            {
                state.still[i] = 0;
            }
            else if(state.still[i] < 10)
            {
                state.still[i] = settled[i] ? state.still[i] + 1 : 0;
                if(state.still[i] == 10)
                {
                    state.anchor[i] = pose[i];
                }
            }
            const float e = state.still[i] == 10 ? state.anchor[i] - pose[i] : 0;
            x[20 + i] = squash(i ? 2 * sinf(e) : 22 * e);
        }
        ++state.tick;
    }

    void observe(const policy::observation &s, float *x)
    {
        const float sp = sinf(s.pitch_rad), cp = cosf(s.pitch_rad);
        const float sy = sinf(s.imu_y_rad), cx = sqrtf(fmaxf(0.f, cp * cp - sy * sy));
        const float sr = sy / fmaxf(.2f, cp), cr = cx / fmaxf(.2f, cp);
        const float v = s.forward_m_s;
        // 原始姿态的第二欧拉角和修正后的 Y 轴陀螺读数直接参与编码。
        // 首拍无历史请求，其余各拍用电流环实际采纳的值。
        const float base[] = {-10 * sp,
                              sy,
                              cx,
                              .8f * s.gyro_y_rad_s,
                              .8f * (cr * s.pitch_rate_rad_s + sr * cp * s.yaw_rate_rad_s),
                              .65f * (cr * cp * s.yaw_rate_rad_s - sr * s.pitch_rate_rad_s),
                              .04f * s.wheel_rad_s[0],
                              .04f * s.wheel_rad_s[1],
                              3 * s.speed_m_s,
                              asinhf(7 * v),
                              .65f * s.turn_rad_s,
                              asinhf(7 * state.command[0]),
                              .65f * state.command[1],
                              .25f * s.iq_a[0],
                              .25f * s.iq_a[1],
                              state.tick ? .25f * s.request_a[0] : 0.f,
                              state.tick ? .25f * s.request_a[1] : 0.f,
                              2 * s.compensation_a[0],
                              2 * s.compensation_a[1],
                              .4f * (s.bus_v - 7.6f)};
        for(uint8_t i = 0; i < 20; ++i)
        {
            x[i] = squash(base[i]);
        }
        // 速度和姿态取更新后的历史，纵杆取更新前的历史。每个有效控制拍只推进一次。
        state.pitch += .004f * (x[0] - state.pitch);
        state.motion += .005f * (x[8] - state.motion);
        x[22] = 4 * v;
        x[23] = tanhf(40 * v);
        x[24] = fabsf(v) / .6f * state.motion;
        x[25] = tanhf(32 * fabsf(v)) * state.pitch;
        x[26] = tanhf(24 * v);
        x[27] = tanhf(78 * fabsf(v)) * state.stick;
        state.stick += .007f * (x[26] - state.stick);
        capture(s, x);
    }

    inline float dot(const float *x, const float *w, int32_t n)
    {
        float result = 0;
        for(int32_t i = 0; i < n; ++i)
        {
            result += x[i] * w[i];
        }
        return result;
    }

    void infer(const float *x, float *hidden, float *result)
    {
        float layer[32], next[32];
        for(uint8_t i = 0; i < 32; ++i)
        {
            layer[i] = tanhf(dot(x, weights::projection[i], 28));
        }
        // 门按重置、更新、候选排列。所有单元都读同一拍旧状态。
        for(uint8_t j = 0; j < 32; ++j)
        {
            float g[3];
            for(uint8_t k = 0; k < 3; ++k)
            {
                const uint8_t i = j + k * 32;
                const float v = dot(hidden, weights::gru_recurrent[i], 32) + weights::recurrent_bias[k][j];
                const float f = dot(x, weights::gru_input[i], 28) + weights::input_bias[k][j];
                g[k] = k == 2 ? tanhf(f + g[0] * v) : 1.f / (1.f + expf(-(f + v)));
            }
            next[j] = g[2] + g[1] * (hidden[j] - g[2]);
        }
        memcpy(hidden, next, sizeof(next));
        // 输出层每个通道依次存放前馈支路与循环支路。
        for(uint8_t j = 0; j < 2; ++j)
        {
            result[j] = dot(x, weights::direct[j], 28);
            result[j] += dot(layer, weights::output[2 * j], 32);
            result[j] += dot(next, weights::output[2 * j + 1], 32);
        }
    }
} // namespace

namespace policy
{
    /** @brief 清除两路隐藏状态、驻停参考及命令和运动历史。 */
    void reset()
    {
        state = {};
    }

    /** @brief 消费一拍物理观测，返回车体前进为正的左右轮补偿前请求，单位 A。 */
    current update(const observation &input)
    {
        float x[28], reflected[28], result[2], other[2];
        observe(input, x);
        for(uint8_t i = 0; i < 28; ++i)
        {
            reflected[i] = (i == 2 || i == 19) ? x[i] : -x[i];
        }
        infer(x, state.hidden[0], result);
        infer(reflected, state.hidden[1], other);
        const float common = .5f * (result[0] - other[0]);
        const float differential = .5f * (result[1] - other[1]);
        return {4 * tanhf(common - differential), 4 * tanhf(common + differential)};
    }
} // namespace policy
