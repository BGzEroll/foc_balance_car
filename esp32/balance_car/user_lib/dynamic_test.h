#pragma once
#include "timing.h"
#include "current_probe.h"
#include "hw/sensor.h"

namespace pwm {extern unsigned mode,decimation;}
namespace dynamic_test {
struct Run { int kind=-1; float amplitude=0, frequency=0, position=0, yaw=0, duration=0; int64_t began=0; bool braking=false; float origin=0, brake_speed=0; int64_t previous=0; };
inline Run run;
inline unsigned quantile(const timing::Histogram &s, float fraction) {
    unsigned count=0;
    for(unsigned i=0;i<256;++i) { count+=s.bins[i]; if(count>=fraction*s.n) return i; }
    return 255;
}
inline void timing_report() {
    __atomic_store_n(&timing::enabled,0U,__ATOMIC_RELEASE);
    timing::duration=esp_timer_get_time()-timing::begins;
    vTaskDelay(pdMS_TO_TICKS(2));
    const char *names[]={"xfer_l","xfer_r","gap_l","gap_r","age_l","age_r","sample_to_compute_l","sample_to_compute_r","compute_l","compute_r","sample_to_latch_l","sample_to_latch_r","imu_jitter","imu_to_control","attitude","lqi","adc10_l","adc10_r","skew10_l","skew10_r","irq10_l","irq10_r","phase_l","phase_r","post_l","post_r","publish_l","publish_r","write10","margin","offset","math10"};
    for(unsigned i=0;i<timing::COUNT;++i) {
        const auto &s=timing::stats[i];
        unsigned w=timing::width(i);
        printf("TIMING %s %lu %.3f %u %u %u %u %lu\n",names[i],(unsigned long)s.n,s.n?float(s.sum)/s.n:0,
               w*quantile(s,.50f),w*quantile(s,.99f),w*quantile(s,.999f),w*quantile(s,.9999f),(unsigned long)s.maximum);
    }
}
inline void counters() {
    using namespace timing;
    printf("RT %u %llu %u %llu %llu\n",duration,isr_cycles,loops,foc_cycles,poll_cycles);
    printf("PHASE %u %u %u\n",floor_ticks,overwritten[0],overwritten[1]);
    printf("TRACE %u %u %u %u %u %u %.7g %.7g %.7g\n",deadline,min_margin,encoder_changes[0],encoder_changes[1],
        max_gap[0],max_gap[1],gyro_sum,acc_sum,pitch_sum);
    printf("SENSE %u %.7g %.7g %.7g %.7g\n",imu_samples,gyro,acc,angle,max_pitch);
    for(auto &s:sig)printf("SIG %u %.7g %.7g %.7g %.7g %.7g %.7g %u %u %u %u\n",
        s.n,s.id2,s.err2,s.iq2,s.iq_sum,s.peak,s.velocity,s.changed,s.shift,s.min_duty,s.max_duty);
    printf("CORE adc=%u i2c=%u/%u\n",timing::adc_core,timing::i2c_core[0],timing::i2c_core[1]);
    for(const auto &w:timing::wheel) {
        printf("WHEEL skipped=%u streak=%u latch=%u/%u/%u/%u bad/total",w.skipped,w.longest,w.late[0],w.late[1],w.late[2],w.late[3]);
        for(int i=0;i<10;i++)printf(" %u/%u",w.bad[i],w.band[i]);
        puts("");
    }
}
inline bool receive(const char *line, int64_t now, const balance::status &b) {
    unsigned mode,dec,pred;
    if(sscanf(line,"PHASE %u",&mode)==1 && mode>=2080 && mode<=3200) {
        timing::floor_ticks=mode;
        printf("PHASE %u\n",mode);
        return true;
    }
    if(sscanf(line,"MODE %u %u %u",&dec,&mode,&pred)==3 && (dec==1||dec==2) && mode<=3 && pred<=2) {
        pwm::decimation=dec;
        pwm::mode=mode;
        timing::prediction=pred;
        printf("MODE %u %u %u\n",dec,mode,pred);
        return true;
    }
    if(!strncmp(line,"PI ",3)) {
        float dl,dr,ql,qr;
        if(sscanf(line+3,"%f %f %f %f",&dl,&dr,&ql,&qr)==4 &&
           dl>=.4f && dl<=1.5f && dr>=.4f && dr<=1.5f && ql>=.4f && ql<=1.5f && qr>=.4f && qr<=1.5f) {
            current_probe::d_scale[0]=dl;current_probe::d_scale[1]=dr;
            current_probe::q_scale[0]=ql;current_probe::q_scale[1]=qr;puts("PI SET");
        } else puts("REJECTED");return true;
    }
    if(!strcmp(line,"CURRENT D")||!strcmp(line,"CURRENT Q")) {
        current_probe::start(line[8]=='Q'?1:0,now);puts("CURRENT_BEGIN");return true;}
    if(!strcmp(line,"HOLD")) {run={}; balance::reference target{};
        target.position_m=b.controller.distance_m;target.yaw_rad=b.measured.yaw_rad;
        balance::set_reference(target);puts("HOLDING");return true;}
    if(!strncmp(line,"ENCODER ",8)) { sensor::use_retained_pointer(line[8]=='1');puts("ENCODER SET");return true; }
    if(!strcmp(line,"PROFILE")) {
        for(auto &v:timing::production)v={};
        __atomic_store_n(&timing::profile,1U,__ATOMIC_RELEASE);
        vTaskDelay(pdMS_TO_TICKS(2000));
        __atomic_store_n(&timing::profile,0U,__ATOMIC_RELEASE);
        vTaskDelay(1);
        for(auto &v:timing::production)printf("FAST %u %llu %u\n",v.n,v.cycles,v.worst);
        puts("END profile");
        return true;
    }
    if(!strcmp(line,"TIMING START")) {
        __atomic_store_n(&timing::enabled,0U,__ATOMIC_RELEASE); vTaskDelay(pdMS_TO_TICKS(2));
        for(auto &s:timing::stats) s={};
        for(auto &w:timing::wheel) w={};
        for(auto &v:timing::sig)v={};
        timing::imu_samples=timing::loops=timing::isr_cycles=timing::foc_cycles=timing::poll_cycles=0;
        timing::gyro=timing::acc=timing::angle=timing::max_pitch=0;
        timing::overwritten[0]=timing::overwritten[1]=timing::deadline=0;
        timing::min_margin=8000;
        for(int i=0;i<2;++i) timing::encoder_changes[i]=timing::max_gap[i]=timing::sample_gap[i]=0;
        timing::pitch_sum=timing::gyro_sum=timing::acc_sum=0;
        timing::begins=esp_timer_get_time();
        __atomic_store_n(&timing::enabled,1U,__ATOMIC_RELEASE); puts("TIMING STARTED"); return true;
    }
    if(!strcmp(line,"TIMING END")) {timing_report(); counters(); return true;}
    if(!strncmp(line,"LQI ",4)) {
        balance::gains g;
        const int count=sscanf(line+4,"%f %f %f %f %f %f %f %f %f %f %f",&g.common[0],&g.common[1],&g.common[2],&g.common[3],&g.common[4],&g.differential[0],&g.differential[1],&g.differential[2],&g.speed_reference_tau_s,&g.speed_reference_lead_s,&g.reference_accel_limit_m_s2);
        if(count>=8 && g.speed_reference_tau_s>=0 && g.speed_reference_tau_s<=.2f && g.speed_reference_lead_s>=0 && g.speed_reference_lead_s<=.25f && g.reference_accel_limit_m_s2>0 && g.reference_accel_limit_m_s2<=1 && run.kind<0)
        {balance::set_gains(g); puts("LQI SET");} else puts("REJECTED"); return true;
    }
    if(!strncmp(line,"TEST ",5)) {
        int kind, repetitions; float amp,freq;
        if(sscanf(line+5,"%d %f %f %d",&kind,&amp,&freq,&repetitions)==4 && b.active && run.kind<0 &&
           kind>=0 && kind<=8 && repetitions>0 && repetitions<=6 && freq>=.125f && freq<=3.0f &&
           fabsf(amp)<=(kind==3 || kind==4 ? 1.5f : kind==6 ? .14f : .28f)) {
            run={kind,amp,freq,b.controller.distance_m,b.measured.yaw_rad,0,now};
            run.origin=b.controller.distance_m;run.previous=now;
            run.duration=kind==0 ? float(repetitions*20) : kind==1 || kind==3 || kind==6 || kind==7 || kind==8 ? repetitions*6.0f : repetitions/freq;
            printf("TEST_BEGIN %d %.4f %.4f %d\n",kind,amp,freq,repetitions);
            puts("DATA_HEADER ms,phase,ref_speed,ref_yaw_rate,speed,distance,pitch,yaw,yaw_rate,cmd_l,cmd_r,iq_l,iq_r,pitch_rate,target_pitch,target_speed,ref_position,ref_yaw,position_integral,yaw_integral,saturated,dt_us,imu_age_us,voltage");
        } else puts("REJECTED");
        return true;
    }
    return false;
}
inline void advance(int64_t now,const balance::status &b,const motor::foc_info &m) {
    current_probe::report(now);
    if(run.kind<0) return;
    if(!b.active || m.fault.active) { puts("TEST_END fault_or_inactive");run={};return; }
    float t=(now-run.began)*1.e-6f, x=t-2.0f, v=0,w=0,p=0,y=0;
    int phase=0;
    const float pi=3.14159265359f;
    if(x>=0) {
        x=fminf(x,run.duration); phase=x<run.duration ? 1 : 2;
        float sign=fmodf(x,6.f)<3.f ? 1.f : -1.f;
        float local=fmodf(x,3.f);
        if(run.kind==1 || run.kind==3 || run.kind==7 || run.kind==8) {
            const float length=run.kind==3 ? .8f : run.kind==8 ? 1.5f : .65f;
            float rate=local<length && x<run.duration ? sign*run.amplitude : 0;
            float integral=sign>0 ? fminf(local,length)*run.amplitude : (length-fminf(local,length))*run.amplitude;
            if(run.kind!=3) {v=rate;p=integral;} else {w=rate;y=integral;}
        } else if(run.kind==2 || run.kind==4 || run.kind==5) {
            float omega=2*pi*run.frequency;
            float rate=x<run.duration ? run.amplitude*sinf(omega*x) : 0;
            float integral=run.amplitude/omega*(1-cosf(omega*x));
            if(run.kind==4) {w=rate;y=integral;} else {v=rate;p=integral;}
            if(run.kind==5) {w=x<run.duration ? .6f*sinf(omega*x) : 0; y=.6f/omega*(1-cosf(omega*x));}
        } else if(run.kind==6) {p=x<run.duration ? (sign>0 ? run.amplitude : 0) : 0;}
    }
    balance::reference target{};
    target.position_m=run.position+p; target.yaw_rad=run.yaw+y;
    target.speed_m_s=v; target.yaw_rate_rad_s=w;
    if(run.kind==7) {
        target.position_m=run.position;
        balance::advance_manual_reference(target,run.braking,run.brake_speed,b.measured,
            b.controller.distance_m,v,w,(now-run.previous)*1.e-6f);
        run.position=target.position_m;
        run.previous=now;
    }
    balance::set_reference(target);
    printf("DATA %u,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%lu,%lu,%.3f\n",
           unsigned(t*1000),phase,v,w,b.measured.speed_m_s,b.controller.distance_m,b.measured.pitch_rad,b.measured.yaw_rad,b.measured.yaw_rate_rad_s,
           b.command.current_A[0],b.command.current_A[1],m.current[0].iq_A,m.current[1].iq_A,b.measured.pitch_rate_rad_s,
           b.command.target_pitch_rad,b.command.target_speed_m_s,target.position_m,target.yaw_rad,b.controller.position_integral,b.controller.yaw_integral,b.command.saturated,
           (unsigned long)b.dt_us,(unsigned long)(b.sample_us-b.imu_us),m.bus_voltage_V);
    if(fabsf(b.controller.distance_m-run.origin)>.32f || fabsf(b.measured.speed_m_s)>.65f) {
        // Emergency motion envelope; a normal completion always continues holding.
        balance::stop();puts("TEST_END motion_limit");run={};return;
    }
    if(t>=run.duration+5) {puts("TEST_END complete_holding");run={};}
}
}
