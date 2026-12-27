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
        float slope, mixed, noise, quant, steady_bias, drag, init_speed, seed, tau_ms;
    };
    struct variation
    {
        float load = 1, order_l = 14, order_r = 14, phase_r = 0, noise_w = 0, stiction = 0, asymmetry = 0,
              vibration = 0, stick_gain = 0, rolling = 0;
    } motor_domain;
    bool scratch_domain = false;
    struct drive
    {
        float iq = 0, dist = 0, z1 = 0, z2 = 0, prev = 0, queue[16]{}, target = 0, applied_comp = 0;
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
            int delay = int(c.lag_ms);
            float fraction = c.lag_ms - delay;
            // [t,t+fraction) 沿用边沿前请求，随后切入新请求。两段均推进实际电流。
            float mean = 0;
            for(int old = 1; old >= 0; --old)
            {
                float span = old ? fraction : 1.f - fraction;
                if(span == 0)
                {
                    continue;
                }
                float req = queue[(tick + 16 - delay - old) % 16];
                target = req == 0 && !c.continuous ? 0 : req - clamp(.65f * dist, -.24f, .24f);
                applied_comp = target - req;
                float cap = .48f * c.voltage;
                target = clamp(target, max(-6.f, (-cap - .00788f * omega) / .09f),
                               min(6.f, (cap - .00788f * omega) / .09f));
                float tau = c.tau_ms > 0 ? c.tau_ms : .31831f;
                float next = target + (iq - target) * expf(-span / tau);
                mean += target * span + (iq - next) * tau;
                iq = next;
            }
            float t = 14 * theta + (i ? -1 : 1) * c.phase;
            if(scratch_domain)
            {
                t = (i ? motor_domain.order_r : motor_domain.order_l) * theta +
                    (i ? motor_domain.phase_r : c.phase);
            }
            float cog = c.cog * (.13f * sinf(t) + .08f * sinf(2 * t + .65f) + .035f * sinf(6 * t));
            if(scratch_domain)
            {
                const float slide = tanhf(omega * 8);
                const float available = mean * c.strength * (i ? 1 : c.left_gain) - cog - .001f * omega;
                const float maximum = c.friction * (1 + motor_domain.asymmetry * slide) +
                                      motor_domain.stiction * expf(-fabsf(omega) * 2);
                // 离散库仑接触，在静摩擦范围内抵消相对运动的驱动力。
                float friction = motor_domain.stick_gain > 0
                                     ? clamp(available + motor_domain.stick_gain * omega, -maximum, maximum)
                                     : maximum * slide;
                return kt * (available - friction);
            }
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
        float o[20], cmd[2], time, real_x, real_v, pitch0, physical_pitch, physical_yaw_rate;
        float left0, strength0;
        bool rising, missed, exited;
        uint32_t random;
        float jitter()
        {
            random = 1664525u * random + 1013904223u;
            return (float(random >> 8) / 8388608.f - 1.f) * c.noise;
        }
        int tick;
        void sense()
        {
            auto q = d->qpos;
            auto v = d->qvel;
            double a = q[3], b = q[4], y = q[5], z = q[6];
            auto& h = history[tick % 16];
            physical_pitch = asinf(clamp(float(2 * (a * y - z * b)), -1.f, 1.f));
            float roll = atan2(2 * (a * b + y * z), 1 - 2 * (b * b + y * y));
            float cr = cosf(roll), sr = sinf(roll);
            float bias = c.steady_bias + c.bias * (c.bias_tau > 0 ? expf(-time / c.bias_tau) : 1.f);
            h.pitch = physical_pitch + bias + jitter();
            h.rate = cr * v[4] - sr * v[5] + jitter() * 12;
            // 原板的第二欧拉角和前向机体角速度，保留独立的读数偏移。
            h.roll = asinf(clamp(sr * cosf(physical_pitch), -1.f, 1.f));
            h.roll_rate = v[3];
            h.yaw = atan2(2 * (a * z + b * y), 1 - 2 * (y * y + z * z));
            physical_yaw_rate = (sr * v[4] + cr * v[5]) / max(.2f, cosf(physical_pitch));
            h.yaw_rate = physical_yaw_rate + jitter() * 12;
            h.wl = v[6];
            h.wr = v[7];
            real_v = v[0] * cosf(h.yaw) + v[1] * sinf(h.yaw);
            real_x += .001f * real_v;
        }
        void reset(settings opt)
        {
            c = opt;
            strength0 = c.strength;
            left0 = c.left_gain;
            random = uint32_t(c.seed);
            rising = abs(c.tilt) > .9f;
            missed = exited = false;
            m->opt.gravity[0] = 9.81 * sin(c.slope);
            m->opt.gravity[2] = -9.81 * cos(c.slope);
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
            d->qvel[0] += c.init_speed;
            for(int j = 6; j < 8; j++)
            {
                d->qvel[j] += c.init_speed / radius;
            }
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
            constexpr int change_tick = 8 * 1000; // 1 ms 机械步
            if(c.mixed && tick >= change_tick)
            {
                float t = (tick - change_tick) * .001f;
                if(c.mixed == 1 || c.mixed == 2)
                {
                    c.voltage = max(6.3f, 8.19f - .31f * t);
                    c.strength = (.72f + .28f * expf(-.22f * t)) * strength0;
                }
                if(c.mixed == 1 || c.mixed == 3)
                {
                    c.left_gain = .67f * left0 * strength0 / c.strength;
                    c.tau_ms = 1.8f;
                }
                if(c.mixed == 1 || c.mixed == 4)
                {
                    c.lag_ms = 5 + 3 * sinf(17.1f * t) * cosf(4.2f * t);
                    c.imu_ms = 6 + 2.5f * sinf(8.21f * t);
                }
            }
            s = history[(tick + 16 - int(roundf(c.imu_ms))) % 16];
            s.roll += c.roll_offset;
            s.wl = history[tick % 16].wl;
            s.wr = history[tick % 16].wr;
            if(scratch_domain)
            {
                s.wl += motor_domain.noise_w * sinf(.071f * tick + c.phase);
                s.wr += motor_domain.noise_w * sinf(.067f * tick + motor_domain.phase_r);
                s.rate += motor_domain.vibration * (fabsf(motors[0].iq) + fabsf(motors[1].iq)) *
                          sinf(.19f * tick + c.phase);
            }
            auto wheel = [&](double a)
            { return c.quant ? round(a * 4096 / (2 * M_PI)) * (2 * M_PI / 4096) : a; };
            s.x = radius * ((wheel(d->qpos[7]) + wheel(d->qpos[8])) * .5 + s.pitch);
            s.v = radius * ((s.wl + s.wr) * .5f + s.rate);
            s.iq_l = motors[0].iq;
            s.iq_r = motors[1].iq;
            s.dist_l = motors[0].dist;
            s.dist_r = motors[1].dist;
            s.volt = c.voltage;
            mem.observe(s, f, turn, dim, o);
            float tilt = abs(s.pitch);
            if(rising)
            {
                if(tilt < .21f && abs(s.rate) < 3.5f)
                {
                    rising = false;
                }
                else if(tilt > 1.25f || tick > 1100 || (tick > 450 && tilt > abs(pitch0) - .1f))
                {
                    missed = true;
                }
            }
            if(!rising && cosf(s.pitch) * cosf(s.roll) < cosf(1.5009831567f))
            {
                exited = true;
            }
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
                d->xfrc_applied[6] = c.drag + ((time >= c.hit_s && time < c.hit_s + .04f) ? c.hit : 0);
                if(scratch_domain && motor_domain.rolling > 0)
                {
                    // 轮地滚阻为对车轮的外力矩，不能并入有反作用力的电机轴摩擦。
                    for(int j = 0; j < 2; j++)
                    {
                        const double tau = -motor_domain.rolling * tanh((d->qvel[6 + j] + d->qvel[4]) * 10);
                        for(int k = 0; k < 3; k++)
                        {
                            d->xfrc_applied[(2 + j) * 6 + 3 + k] = tau * d->xmat[9 + 3 * k + 1];
                        }
                    }
                }
                mj_step(m, d);
                ++tick;
                time = tick * .001f;
                sense();
            }
            auto& h = history[tick % 16];
            if(scratch_domain)
            {
                return isfinite(real_x) && !d->warning[mjWARN_BADQACC].number;
            }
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
                   float* trace, float* observations, const float* noise)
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
            policy::act(p, dim, w, flags & 1, flags & 2, e.o, u, noise ? noise + 2 * i : nullptr);
        }
        if(observations)
        {
            memcpy(observations + i * dim, e.o, dim * sizeof(float));
        }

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
                     e.physical_pitch,
                     e.physical_yaw_rate,
                     float(e.d->ncon),
                     float(!p ? balance::instance.active : !e.rising && !e.missed && !e.exited),
                     float(e.d->warning[mjWARN_BADQACC].number),
                     e.motors[0].target,
                     e.motors[1].target,
                     s.roll,
                     e.history[e.tick % 16].yaw,
                     float(e.missed),
                     float(e.exited),
                     e.mem.x,
                     e.mem.yaw,
                     s.volt};
        memcpy(trace + 33 * i, a, sizeof(a));
        if((e.missed || e.exited) && !(flags & 4))
        {
            return i + 1;
        }
        if(!e.advance(u))
        {
            if(e.d->warning[mjWARN_BADQACC].number || !isfinite(e.real_x))
            {
                trace[33 * i + 23] = 1;
            }
            return i + 1;
        }
    }
    return n;
}
extern "C" void predict(const float* p, int d, int w, int flags, const float* x, float* u)
{
    policy::act(p, d, w, flags & 1, flags & 2, x, u);
}

extern "C" void circuit(const float* commands, int n, float lag, float* data)
{
    settings c{};
    c.voltage = 8;
    c.strength = c.left_gain = 1;
    c.lag_ms = lag;
    drive d{};
    for(int i = 0; i < n; i++)
    {
        // 合成使残差为零的输入，仅验证延迟与电流解析积分。
        float omega = d.prev + d.iq * .44f;
        float t = d.tick(commands[i], omega, 0, 0, i, c);
        data[2 * i] = d.iq;
        data[2 * i + 1] = t / kt + .001f * omega;
    }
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
        rewards[i] =
            .005f * (7.2f - 2.1f * tanhf(sq((e.real_v - e.cmd[0]) / .16f)) -
                     1.35f * tanhf(sq((e.physical_yaw_rate - e.cmd[1]) / .85f)) -
                     1.9f * tanhf(sq(e.physical_pitch / .19f)) - .85f * tanhf(sq((e.mem.x - e.s.x) / .1f)) -
                     .55f * tanhf(sq(e.o[9] / .28f)) - .04f * current - .18f * change);
        if(!e.advance(u))
        {
            rewards[i] -= 2.5f;
            return i + 1;
        }
    }
    return n;
}
