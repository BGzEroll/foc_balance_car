#include "controller/balance.h"
#include "test_plant.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

void run(double gain, bool delay, double tilt, bool disturbance)
{
    balance::gains tuning;
    balance::state state;
    balance::limits limit;
    balance::reference target;
    double x[6]={0,0,tilt,0,0,0}, previous[2]={}, peak=0;
    for(unsigned step=0;step<5000;++step)
    {
        balance::observation measured;
        measured.wheel_position_m=x[0];measured.speed_m_s=x[1];
        measured.pitch_rad=x[2]+tuning.pitch_trim_rad;measured.pitch_rate_rad_s=x[3];
        measured.yaw_rad=x[4];measured.yaw_rate_rad_s=x[5];
        target.position_m=step>=400?.08f:0.f;
        target.yaw_rad=step>=400?.35f:0.f;
        const auto out=balance::update(measured,target,limit,state,.005f,tuning);
        const double u[2]={out.current_A[0]+out.current_A[1],out.current_A[1]-out.current_A[0]};
        for(float current:out.current_A) {assert(std::isfinite(current));assert(std::abs(current)<=4.00001);peak=std::fmax(peak,std::abs(current));}
        double next[6]={};
        for(unsigned i=0;i<6;++i)
        {
            for(unsigned j=0;j<6;++j)next[i]+=plant_a[i][j]*x[j];
            for(unsigned j=0;j<2;++j)
                next[i]+=plant_b[i][j]*(gain*(delay?previous[j]:u[j])+(disturbance&&step>=1000?(j==0?.3:.1):0));
        }
        for(unsigned i=0;i<6;++i)x[i]=next[i];
        for(unsigned i=0;i<2;++i)previous[i]=u[i];
        assert(std::abs(x[2])<.6);
    }
    assert(std::abs(x[0]-.08)<.002);
    assert(std::abs(x[1])<.002);
    assert(std::abs(x[2])<.002);
    assert(std::abs(x[4]-.35)<.01);
    std::printf("gain=%.1f delay=%d initial_pitch=%.2f disturbance=%d final_x=%.6f final_yaw=%.6f peak_A=%.3f\n",gain,delay,tilt,disturbance,x[0],x[4],peak);
}
int main()
{
    for(double gain:{.6,1.,1.4})
        for(bool delay:{false,true})
            for(double tilt:{-.15,.15})run(gain,delay,tilt,true);
    balance::gains tuning;balance::state state;balance::limits limit;balance::reference target;
    balance::observation m;m.wheel_position_m=100;m.pitch_rad=tuning.pitch_trim_rad;
    auto out=balance::update(m,target,limit,state,.005f,tuning);
    assert(std::abs(out.current_A[0])<1e-6);
    m.yaw_rad=3.13159265f;target.yaw_rad=-3.13159265f;
    out=balance::update(m,target,limit,state,.005f,tuning);
    assert(std::abs(out.current_A[0])<.2); // shortest heading error across wrap
    state={};state.first_sample=false;target={};m={};m.pitch_rad=1;m.wheel_position_m=1;
    out=balance::update(m,target,limit,state,.005f,tuning);
    assert(out.saturated && state.position_integral==0); // no windup into current limit
    m.wheel_position_m=-.1f;
    out=balance::update(m,target,limit,state,.005f,tuning);
    assert(out.saturated && state.position_integral>0); // permit unwinding
    std::puts("LQI controller checks passed");
}
