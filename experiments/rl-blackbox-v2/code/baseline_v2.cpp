#include "balance.h"
#include "motor_observer.h"

struct Controller {
    balance::state inner{};
    balance::reference target{};
    motor_observer::state observer[2]{};
    float previous_angles[2]{};
    bool init=false;
    bool braking=false;
    float brake_speed=0;
};

extern "C" Controller *baseline_new() { return new Controller{}; }
extern "C" void baseline_free(Controller *s) { delete s; }
extern "C" void baseline_reset(Controller *s) { *s={}; }
extern "C" void baseline_step(Controller *s,const float *z,const float *wheels,const float *iq,
                              const float *cmd,float dt,int dob,const float *gain,const float *target,float *out) {
    balance::observation m{};
    m.pitch_rad=z[0];m.pitch_rate_rad_s=z[1];m.yaw_rad=z[4];m.yaw_rate_rad_s=z[5];
    m.speed_m_s=z[6];m.wheel_position_m=z[7];
    if (!s->init) {
        s->target.yaw_rad=m.yaw_rad;
        s->previous_angles[0]=wheels[0];s->previous_angles[1]=wheels[1];
        s->init=true;
    }
    balance::advance_manual_reference(s->target,s->braking,s->brake_speed,m,s->inner.distance_m,
                                      cmd[0],cmd[1],dt);
    if (target) {
        s->target.position_m=target[0];
        s->target.yaw_rad=target[1];
    }
    balance::gains g{};
    if (gain) {
        for (int i=0;i<5;++i)g.common[i]=gain[i];
        for (int i=0;i<3;++i)g.differential[i]=gain[5+i];
        g.pitch_trim_rad=gain[8];
    }
    balance::limits l{};
    l.speed_m_s=.9f;
    const auto q=balance::update(m,s->target,l,s->inner,dt,g);
    for (int i=0;i<2;++i) {
        auto &o=s->observer[i];
        const float delta=wheels[i]-s->previous_angles[i];
        o.update(delta,dt,440.f*iq[i],o.tracking_bandwidth_rad_s());
        s->previous_angles[i]=wheels[i];
        // Firmware mechanical compensation law, sampled at the simulated encoder rate.
        const float corr=dob && q.current_A[i]!=0.f ?
            fmaxf(-.35f,fminf(.35f,-.25f*o.disturbance_rad_s2/440.f)):0.f;
        out[i]=fmaxf(-4.f,fminf(4.f,q.current_A[i]+corr));
    }
}
