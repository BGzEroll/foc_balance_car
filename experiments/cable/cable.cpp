#include "../rl200/plant.cpp"
#include "../scratch/actor.h"
#include "drive.h"
using namespace std;
extern "C" void infer(const float* p, int n, const float* x, float* state, float* z, int mirror, int direct)
{
    cable::predict(p, n, x, state, z, mirror, direct);
}
extern "C" int rollout(const float* args, const float* actions, const float* theta, const int* size,
                       float* records, float* obs, float* hidden)
{
    settings opt;
    memcpy(&opt, args, sizeof(opt));
    const int n = size[0], dim = size[1], ref = size[2], clear = size[3], mirror = size[4], direct = size[5];
    scratch::memory old{};
    cable::memory mem{};
    scratch_domain = true;
    memcpy(&motor_domain, args + 26, sizeof(motor_domain));
    static const double mass = e.m->body_mass[1],
                        inertia[3] = {e.m->body_inertia[3], e.m->body_inertia[4], e.m->body_inertia[5]},
                        center = e.m->body_ipos[3];
    e.m->body_mass[1] = mass * motor_domain.load;
    for(int j = 0; j < 3; j++)
    {
        e.m->body_inertia[3 + j] = inertia[j] * motor_domain.load;
    }
    e.m->body_ipos[3] = center + args[36];
    e.reset(opt);
    bool was_active = !e.rising;
    float comp[2]{};
    double origin[2]{};
    for(int i = 0; i < n; i++)
    {
        const float* a = actions + i * 17;
        e.obs(a[0], a[1], 19);
        auto s = e.s;
        float* x = obs + i * dim;
        float* state = dim == 16 ? old.h : mem.h;
        if(clear)
        {
            memset(state, 0, 64 * sizeof(float));
        }
        memcpy(hidden + i * 64, state, 64 * sizeof(float));
        float z[2]{};
        if(dim == 16)
        {
            scratch::observation o{s.pitch, s.rate, s.roll, s.roll_rate, s.yaw,    s.yaw_rate, s.x,   s.v,
                                   s.wl,    s.wr,   s.iq_l, s.iq_r,      s.dist_l, s.dist_r,   s.volt};
            scratch::observe(old, o, a[0], a[1], x, 4);
            if(ref == 0 || (ref == 3 && !a[0]))
            {
                x[4] = 0;
            }
            if(ref == 2)
            {
                cable::sample sample{s.pitch, s.rate, s.roll, s.roll_rate, s.yaw,   s.yaw_rate, s.x,   s.v,
                                     s.wl,    s.wr,   s.iq_l, s.iq_r,      comp[0], comp[1],    s.volt};
                float extra[22];
                cable::observe(mem, sample, a[0], a[1], extra, 22, 2, 0);
                if(!a[0])
                {
                    x[4] = extra[20] * (6.f / 22);
                }
            }
            if(!direct)
            {
                x[3] = 0;
            }
            scratch::predict(theta, 32, 32, mirror, x, state, z);
        }
        else
        {
            cable::sample sample{s.pitch, s.rate, s.roll, s.roll_rate, s.yaw,   s.yaw_rate, s.x,   s.v,
                                 s.wl,    s.wr,   s.iq_l, s.iq_r,      comp[0], comp[1],    s.volt};
            cable::observe(mem, sample, a[0], a[1], x, dim, ref, size[6]);
            cable::predict(theta, dim, x, state, z, mirror, direct);
        }
        float common = z[0] + a[2], diff = z[1] + a[3];
        float u[] = {clamp(4 * tanhf(common - diff) + a[4], -4.f, 4.f),
                     clamp(4 * tanhf(common + diff) + a[5], -4.f, 4.f)};
        auto& b = e.history[e.tick % 16];
        // 连接点在机体系内固定。单向绳沿固定世界方向，松弛段不传力。
        const auto* R = e.d->xmat + 9;
        double arm[3]{R[1] * a[13] + R[2] * a[12], R[4] * a[13] + R[5] * a[12], R[7] * a[13] + R[8] * a[12]};
        auto* pos = e.d->qpos;
        auto* vel = e.d->qvel;
        if(!i)
        {
            for(int j = 0; j < 2; j++)
            {
                origin[j] = pos[j] + arm[j];
            }
        }
        double omega[3];
        mju_mulMatVec3(omega, R, vel + 3);
        double dv[3];
        mju_cross(dv, omega, arm);
        float length = -a[9], speed = 0;
        for(int j = 0; j < 2; j++)
        {
            length += (origin[j] - pos[j] - arm[j]) * a[7 + j];
            speed -= (vel[j] + dv[j]) * a[7 + j];
        }
        float tension = length > 0 ? clamp(a[10] * length + a[11] * speed, 0.f, a[14]) : 0;
        float fx = a[6] + a[7] * tension, fy = a[15] + a[8] * tension;
        double force[3] = {fx, fy, 0}, torque[3];
        for(int j = 0; j < 3; j++)
        {
            arm[j] += pos[j] - e.d->xipos[3 + j];
        }
        mju_cross(torque, arm, force);
        auto* wrench = e.d->xfrc_applied + 6;
        wrench[1] = fy;
        for(int j = 0; j < 3; j++)
        {
            wrench[3 + j] = torque[j];
        }
        wrench[5] += a[16];
        e.c.drag = args[22] + fx;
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
                       float(mem.still[0]),
                       float(mem.still[1]),
                       s.volt,
                       z[0],
                       z[1],
                       comp[0],
                       comp[1],
                       float(pos[0]),
                       float(pos[1]),
                       0,
                       fx,
                       fy,
                       float(wrench[4]),
                       float(wrench[5]),
                       tension,
                       e.c.lag_ms,
                       e.c.imu_ms,
                       e.c.strength,
                       e.c.tau_ms,
                       e.c.left_gain};
        static_assert(sizeof(row) == 50 * sizeof(float));
        float* dest = records + 50 * i;
        memcpy(dest, row, sizeof(row));
        if(e.missed || e.exited)
        {
            return i + 1;
        }
        if(cosf(s.pitch) * cosf(s.roll) < cosf(.82f) && (!e.rising || s.pitch * opt.tilt < 0))
        {
            dest[39] = 3;
            return i + 1;
        }
        for(int j = 0; j < 2; j++)
        {
            mem.last[j] = old.last[j] = u[j];
        }
        if(!e.advance(u))
        {
            dest[23] = 1;
            dest[39] = 1;
            return i + 1;
        }
        for(int j = 0; j < 2; j++)
        {
            comp[j] = e.motors[j].applied_comp;
        }
        if(was_active)
        {
            for(int k = 0; k < e.d->ncon; k++)
            {
                auto& c = e.d->contact[k];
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
