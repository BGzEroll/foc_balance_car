#include "../rl200/plant.cpp"
#include "actor.h"
using namespace std;
extern "C" void infer(const float* p, int h, int w, int mirror, const float* x, float* state, float* y)
{
    scratch::predict(p, h, w, mirror, x, state, y);
}
extern "C" int rollout(const float* args, const float* actions, const float* theta, const int* size,
                       float* records, float* obs, float* hidden)
{
    settings opt;
    memcpy(&opt, args, sizeof(opt));
    const int n = size[0], h = size[1], w = size[2], mirror = size[3], mode = size[4], clear = size[5],
              baseline = size[6];
    scratch::memory mem{};
    scratch_domain = true;
    memcpy(&motor_domain, args + 26, sizeof(motor_domain));
    static double mass = e.m->body_mass[1],
                  inertia[3] = {e.m->body_inertia[3], e.m->body_inertia[4], e.m->body_inertia[5]};
    e.m->body_mass[1] = mass * motor_domain.load;
    for(int j = 0; j < 3; j++)
    {
        e.m->body_inertia[3 + j] = inertia[j] * motor_domain.load;
    }
    e.reset(opt);
    if(baseline == 1)
    {
        balance::instance = {};
        balance::start();
        now = 0;
        left = right = 0;
        if(!e.rising)
        {
            balance::instance.previous_ready = true;
            balance::instance.output_enabled = true;
            balance::instance.active = true;
            balance::requested_action = balance::action::none;
        }
    }
    bool was_active = !e.rising;
    for(int i = 0; i < n; i++)
    {
        const float* a = actions + i * 7;
        e.obs(a[0], a[1], 19);
        auto s = e.s;
        scratch::observation o{s.pitch, s.rate, s.roll, s.roll_rate, s.yaw,    s.yaw_rate, s.x,   s.v,
                               s.wl,    s.wr,   s.iq_l, s.iq_r,      s.dist_l, s.dist_r,   s.volt};
        float* x = obs + i * scratch::inputs;
        scratch::observe(mem, o, a[0], a[1], x, mode);
        if(clear)
        {
            memset(mem.h, 0, sizeof(mem.h));
        }
        if(h)
        {
            memcpy(hidden + 2 * h * i, mem.h, sizeof(float) * 2 * h);
        }
        float z[2]{}, raw[2]{};
        if(baseline == 1)
        {
            pitch = s.pitch;
            rate = s.rate;
            speed = s.v;
            heading = s.yaw;
            yr = s.yaw_rate;
            odom = s.x;
            stick = a[0] / .9f;
            rotation = a[1] / 3.14159265f;
            balance::tick();
            raw[0] = left;
            raw[1] = right;
        }
        else if(baseline == 2)
        {
            policy::act(theta, 19, 24, true, false, e.o, raw);
        }
        else
        {
            scratch::predict(theta, h, w, mirror, x, mem.h, z);
            float common = z[0] + a[2], diff = z[1] + a[3];
            raw[0] = 4 * tanhf(common - diff);
            raw[1] = 4 * tanhf(common + diff);
        }
        float u[] = {clamp(raw[0] + a[4], -4.f, 4.f), clamp(raw[1] + a[5], -4.f, 4.f)};
        auto& b = e.history[e.tick % 16];
        float row[] = {e.time,
                       a[0],
                       a[1],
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
                       float(!e.rising && !e.missed && !e.exited),
                       float(e.d->warning[mjWARN_BADQACC].number),
                       e.motors[0].target,
                       e.motors[1].target,
                       s.roll,
                       b.yaw,
                       float(e.missed),
                       float(e.exited),
                       mem.anchor,
                       mem.heading,
                       s.volt,
                       z[0],
                       z[1],
                       raw[0],
                       raw[1],
                       float(e.d->qpos[7]),
                       float(e.d->qpos[8]),
                       0,
                       e.c.lag_ms,
                       e.c.imu_ms,
                       e.c.strength,
                       e.c.tau_ms,
                       e.c.left_gain};
        static_assert(sizeof(row) == 45 * sizeof(float));
        float* dest = records + 45 * i;
        memcpy(dest, row, sizeof(row));
        if(e.missed || e.exited)
        {
            return i + 1;
        }
        mem.last[0] = u[0];
        mem.last[1] = u[1];
        e.c.drag = args[22] + a[6];
        bool ok = e.advance(u);
        if(!ok)
        {
            dest[23] = e.d->warning[mjWARN_BADQACC].number || !isfinite(e.real_x);
            dest[39] = 1;
            return i + 1;
        }
        if(was_active)
        {
            for(int j = 0; j < e.d->ncon; j++)
            {
                auto& c = e.d->contact[j];
                if(e.m->geom_bodyid[c.geom[0]] == 1 || e.m->geom_bodyid[c.geom[1]] == 1)
                {
                    dest[39] = 2;
                    return i + 1;
                }
            }
        }
        was_active = !e.rising;
    }
    return n;
}
