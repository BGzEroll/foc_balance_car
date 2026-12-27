#include "policy.h"
#include "controller.inc"
#include <mujoco/mujoco.h>
#include <cstring>
#include <algorithm>
#include <cstdio>
#include <array>

namespace
{
    using namespace std;
    constexpr float radius = .0325f;
    constexpr float kt = .0118141906f;
    struct settings
    {
        float tilt, spin, mu, strength, left_gain, lag_ms, imu_ms, bias, cog, friction, phase, voltage, hit,
            hit_s, continuous, roll_offset, bias_tau;
    };
    struct drive
    {
        float iq = 0, dist = 0, z1 = 0, z2 = 0, prev = 0, queue[16]{}, vel = 0;
        // 角加速度残差经三个离散极点，输入为已经发生的机械运动与上一毫秒实际电流。
        float tick(float cmd, float omega, float theta, int i, int tick, const settings& c)
        {
            float a = (omega - prev) * 1000.f / 440.f - iq;
            prev = omega;
            float w = .0062831853f * (25 + 40 * min(1.f, abs(omega) * 2));
            float k = w / (1 + w);
            z1 += k * (a - z1);
            z2 += k * (z1 - z2);
            dist += k * (z2 - dist);
            queue[tick % 16] = cmd;
            float req = queue[(tick + 16 - int(c.lag_ms)) % 16];
            float target = req == 0 && !c.continuous ? 0 : req - clamp(.65f * dist, -.24f, .24f);
            float cap = .48f * c.voltage;
            target = clamp(target, max(-6.f, (-cap - .00788f * omega) / .09f),
                           min(6.f, (cap - .00788f * omega) / .09f));
            float tau = .00031831f;
            // 指令边沿到 PWM 的小数延迟，均值力矩按解析积分，端点电流供下一拍使用。
            float span = 1.f - (c.lag_ms - floorf(c.lag_ms));
            float next = target + (iq - target) * expf(-span * .001f / tau);
            float mean = iq * (1 - span) + target * span + (iq - next) * (1000 * tau);
            iq = next;
            float t = 14 * theta + (i ? -1 : 1) * c.phase;
            float cog = c.cog * (.13f * sinf(t) + .08f * sinf(2 * t + .65f) + .035f * sinf(6 * t));
            return kt * (mean * c.strength * (i ? 1 : c.left_gain) - cog - c.friction * tanhf(omega * 8) -
                         .001f * omega);
        }
    };
    struct env
    {
        mjModel* m;
        mjData* d;
        settings c;
        drive motors[2];
        policy::memory mem;
        policy::state history[16], s;
        float o[20], cmd[2], time, real_x, real_v, pitch0;
        int tick;
        void sense()
        {
            auto q = d->qpos;
            auto v = d->qvel;
            double a = q[3], b = q[4], y = q[5], z = q[6];
            auto& h = history[tick % 16];
            h.pitch = asinf(clamp(float(2 * (a * y - z * b)), -1.f, 1.f)) +
                      c.bias * (c.bias_tau > 0 ? expf(-time / c.bias_tau) : 1.f);
            h.rate = v[4];
            h.roll = atan2(2 * (a * b + y * z), 1 - 2 * (b * b + y * y));
            h.roll_rate = v[3];
            h.yaw = atan2(2 * (a * z + b * y), 1 - 2 * (y * y + z * z));
            h.yaw_rate = v[5];
            h.wl = v[6];
            h.wr = v[7];
            real_v = v[0] * cosf(h.yaw) + v[1] * sinf(h.yaw);
            real_x += .001f * real_v;
        }
        void reset(settings opt)
        {
            c = opt;
            mj_resetData(m, d);
            m->geom_friction[0] = c.mu;
            d->qpos[2] = .03245;
            d->qpos[3] = cos(c.tilt / 2);
            d->qpos[5] = sin(c.tilt / 2);
            if(abs(c.tilt) > .9f)
            {
                for(int i = 0; i < 180; ++i)
                {
                    mj_step(m, d);
                }
            }
            d->qvel[4] = c.spin;
            tick = 0;
            time = 0;
            real_x = 0;
            for(auto& v : motors)
            {
                v = drive{};
            }
            mem = {};
            sense();
            real_x = 0;
            pitch0 = history[0].pitch;
            for(int i = 1; i < 16; ++i)
            {
                history[i] = history[0];
            }
        }
        void obs(float f, float turn, int dim)
        {
            cmd[0] = f;
            cmd[1] = turn;
            s = history[(tick + 16 - int(c.imu_ms)) % 16];
            s.roll += c.roll_offset;
            s.wl = history[tick % 16].wl;
            s.wr = history[tick % 16].wr;
            s.x = radius * ((d->qpos[7] + d->qpos[8]) * .5 + s.pitch);
            s.v = radius * ((s.wl + s.wr) * .5f + s.rate);
            s.iq_l = motors[0].iq;
            s.iq_r = motors[1].iq;
            s.dist_l = motors[0].dist;
            s.dist_r = motors[1].dist;
            s.volt = c.voltage;
            mem.observe(s, f, turn, dim, o);
        }
        bool advance(const float* u)
        {
            for(int j = 0; j < 2; ++j)
            {
                mem.last[j] = u[j];
            }
            for(int k = 0; k < 5; ++k)
            {
                for(int j = 0; j < 2; ++j)
                {
                    d->ctrl[j] = motors[j].tick(u[j], d->qvel[j + 6], d->qpos[j + 7], j, tick, c);
                }
                d->xfrc_applied[6] = (time >= c.hit_s && time < c.hit_s + .04f) ? c.hit : 0;
                mj_step(m, d);
                ++tick;
                time = tick * .001f;
                sense();
            }
            auto& h = history[tick % 16];
            return abs(h.pitch) < 1.37f && abs(h.roll) < .85f && d->qpos[2] < .15 && isfinite(real_x) &&
                   !d->warning[mjWARN_BADQACC].number;
        }
    };
    env e{};
} // namespace
extern "C" int load(const char* filename)
{
    char error[1024] = {};
    if(e.m)
    {
        mj_deleteData(e.d);
        mj_deleteModel(e.m);
    }
    e.m = mj_loadXML(filename, nullptr, error, 1024);
    if(!e.m)
    {
        fprintf(stderr, "%s\n", error);
        return 0;
    }
    e.d = mj_makeData(e.m);
    return 1;
}
extern "C" int run(const settings* opt, int n, const float* cmds, const float* p, int dim, int w, int flags,
                   float* trace, float* observations)
{
    e.reset(*opt);
    if(!p)
    {
        balance::instance = {};
        balance::start();
        now = 0;
        left = right = 0;
        if(abs(opt->tilt) < .21f)
        {
            balance::instance.previous_ready = true;
            balance::instance.output_enabled = true;
            balance::instance.active = true;
            balance::requested_action = balance::action::none;
        }
    }
    for(int i = 0; i < n; ++i)
    {
        e.obs(cmds[2 * i], cmds[2 * i + 1], dim);
        auto& s = e.s;
        float u[2];
        if(!p)
        {
            pitch = s.pitch;
            rate = s.rate;
            speed = s.v;
            heading = s.yaw;
            yr = s.yaw_rate;
            odom = s.x;
            stick = e.cmd[0] / .90f;
            rotation = e.cmd[1] / 3.14159265f;
            balance::tick();
            u[0] = left;
            u[1] = right;
        }
        else if(flags & 4)
        {
            u[0] = p[2 * i];
            u[1] = p[2 * i + 1];
        }
        else
        {
            policy::act(p, dim, w, flags & 1, flags & 2, e.o, u);
        }
        if(observations)
        {
            memcpy(observations + i * dim, e.o, dim * sizeof(float));
        }
        auto& h = e.history[e.tick % 16];
        float a[] = {e.time,
                     e.cmd[0],
                     e.cmd[1],
                     s.pitch,
                     s.rate,
                     s.yaw,
                     s.yaw_rate,
                     s.x,
                     s.v,
                     s.wl,
                     s.wr,
                     u[0],
                     u[1],
                     s.iq_l,
                     s.iq_r,
                     s.dist_l,
                     s.dist_r,
                     e.real_x,
                     e.real_v,
                     h.pitch,
                     h.yaw_rate,
                     float(e.d->ncon),
                     float(!p && balance::instance.active),
                     float(e.d->warning[mjWARN_BADQACC].number)};
        memcpy(trace + 24 * i, a, sizeof(a));
        if(!e.advance(u))
        {
            return i + 1;
        }
    }
    return n;
}
extern "C" void predict(const float* p, int d, int w, int flags, const float* x, float* u)
{
    policy::act(p, d, w, flags & 1, flags & 2, x, u);
}

// PPO 的高斯探索只在主机仿真中生效，噪声作用于 tanh 之前。
extern "C" int sample_policy(const settings* opt, int n, const float* cmds, const float* p,
                             const float* noise, float* obs, float* raw, float* rewards)
{
    e.reset(*opt);
    for(int i = 0; i < n; ++i)
    {
        e.obs(cmds[2 * i], cmds[2 * i + 1], 19);
        float a[2], b[2], mir[19], u[2];
        for(int j = 0; j < 19; ++j)
        {
            mir[j] = policy::even(j, 19) ? e.o[j] : -e.o[j];
        }
        policy::forward(p, 19, 24, e.o, a);
        policy::forward(p, 19, 24, mir, b);
        memcpy(obs + 19 * i, e.o, sizeof(float) * 19);
        float change = 0, current = 0;
        for(int j = 0; j < 2; ++j)
        {
            raw[2 * i + j] = .5f * (a[j] - b[j]) + noise[2 * i + j];
            u[j] = 4 * tanhf(raw[2 * i + j]);
            float diff = u[j] - e.mem.last[j];
            change += diff * diff;
            current += e.motors[j].iq * e.motors[j].iq;
        }
        auto sq = [](float x) { return x * x; };
        auto& h = e.history[e.tick % 16];
        rewards[i] = .005f * (7.2f - 2.1f * tanhf(sq((e.real_v - e.cmd[0]) / .16f)) -
                              1.35f * tanhf(sq((h.yaw_rate - e.cmd[1]) / .85f)) -
                              1.9f * tanhf(sq(h.pitch / .19f)) - .85f * tanhf(sq((e.mem.x - e.s.x) / .1f)) -
                              .55f * tanhf(sq(e.o[9] / .28f)) - .04f * current - .18f * change);
        if(!e.advance(u))
        {
            rewards[i] -= 2.5f;
            return i + 1;
        }
    }
    return n;
}
