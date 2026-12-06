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
struct Pulse { double peak=0, current=0, response50=0; };
Pulse pulse(float tau, float lead=balance::gains{}.speed_reference_lead_s,
            float cap=balance::gains{}.reference_accel_limit_m_s2)
{
    balance::gains tuning;tuning.speed_reference_tau_s=tau;
    tuning.speed_reference_lead_s=lead;tuning.reference_accel_limit_m_s2=cap;
    if(tau==0) {tuning.speed_reference_lead_s=0;}
    balance::state state;balance::limits limit;balance::reference target;
    double x[6]={};Pulse result;
    for(unsigned step=0;step<1600;++step)
    {
        target.speed_m_s=step>=200&&step<330?.16f:step>=800&&step<930?-.16f:0.f;
        target.position_m+=.005f*target.speed_m_s;
        balance::observation m;m.wheel_position_m=x[0];m.speed_m_s=x[1];
        m.pitch_rad=x[2]+tuning.pitch_trim_rad;m.pitch_rate_rad_s=x[3];m.yaw_rad=x[4];m.yaw_rate_rad_s=x[5];
        const auto out=balance::update(m,target,limit,state,.005f,tuning);
        const double u[2]={out.current_A[0]+out.current_A[1],out.current_A[1]-out.current_A[0]};
        result.peak=std::fmax(result.peak,std::abs(x[1]));result.current=std::fmax(result.current,std::abs(u[0])/2);
        if(step>=200&&x[1]>=.08&&result.response50==0)result.response50=(step-200)*.005;
        double next[6]={};
        for(unsigned i=0;i<6;++i) {
            for(unsigned j=0;j<6;++j)next[i]+=plant_a[i][j]*x[j];
            for(unsigned j=0;j<2;++j)next[i]+=plant_b[i][j]*u[j];
        }
        for(unsigned i=0;i<6;++i)x[i]=next[i];
    }
    return result;
}
int main()
{
    const auto raw=pulse(0),shaped=pulse(balance::gains{}.speed_reference_tau_s);
    assert(shaped.current<raw.current*.75 && shaped.peak<.27);
    assert(shaped.response50>0 && shaped.response50<.35);
    std::printf("Pulse raw/shaped peak %.4f/%.4f m/s current %.4f/%.4f A t50 %.3f/%.3f s\n",raw.peak,shaped.peak,raw.current,shaped.current,raw.response50,shaped.response50);
    {
        balance::gains tuning;balance::state state;balance::limits limit;balance::reference target;
        bool braking=false;float brake_speed=0;double x[6]={}, tracking_error=0, stop_speed=0;
        for(unsigned step=0;step<2400;++step) {
            balance::observation m;m.wheel_position_m=x[0];m.speed_m_s=x[1];m.pitch_rad=x[2]+tuning.pitch_trim_rad;
            m.pitch_rate_rad_s=x[3];m.yaw_rad=x[4];m.yaw_rate_rad_s=x[5];
            const float speed=step>=200&&step<1200?.16f:0.f;
            balance::advance_manual_reference(target,braking,brake_speed,m,x[0],speed,0,.005f);
            const auto out=balance::update(m,target,limit,state,.005f,tuning);
            const double u[2]={out.current_A[0]+out.current_A[1]+.2,out.current_A[1]-out.current_A[0]};
            if(step>=1000&&step<1200)tracking_error=std::fmax(tracking_error,std::abs(x[1]-.16));
            if(step>=1600)stop_speed=std::fmax(stop_speed,std::abs(x[1]));
            double next[6]={};for(unsigned i=0;i<6;++i) {
                for(unsigned j=0;j<6;++j)next[i]+=plant_a[i][j]*x[j];
                for(unsigned j=0;j<2;++j)next[i]+=plant_b[i][j]*u[j];
            }
            for(unsigned i=0;i<6;++i)x[i]=next[i];
        }
        std::printf("Manual reference with constant load: late tracking error %.5f, stopped speed %.5f m/s\n",tracking_error,stop_speed);
        assert(tracking_error<.02 && stop_speed<.02 && !braking);
    }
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
    return 0;
}
