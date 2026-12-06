#pragma once
#include "hw/sensor.h"
#include <cstdio>

// Two seconds at the native DMP rate; print only after acquisition completes.
namespace dmp_probe {
struct Sample { uint32_t us, sequence; float q[4], rate[3], wheel[2]; };
inline Sample samples[400];
inline uint32_t state=0; // 0 idle, 1 requested, 2 recording, 3 ready
inline unsigned captured=0, printed=0;
inline bool start() {
    uint32_t idle=0;
    return __atomic_compare_exchange_n(&state,&idle,1U,false,__ATOMIC_RELEASE,__ATOMIC_RELAXED);
}
inline void record(const sensor::imu_data &imu, float left, float right) {
    const auto current=__atomic_load_n(&state,__ATOMIC_ACQUIRE);
    if(current==1) {captured=0;__atomic_store_n(&state,2U,__ATOMIC_RELAXED);}
    else if(current!=2) return;
    auto &s=samples[captured++];s.us=uint32_t(imu.timestamp_us);s.sequence=imu.sequence;
    for(unsigned i=0;i<4;++i) s.q[i]=imu.quaternion[i];
    for(unsigned i=0;i<3;++i) s.rate[i]=imu.gyro[i];
    s.wheel[0]=left;s.wheel[1]=right;
    if(captured==400) __atomic_store_n(&state,3U,__ATOMIC_RELEASE);
}
inline void report() {
    if(__atomic_load_n(&state,__ATOMIC_ACQUIRE)!=3) return;
    if(printed==0) puts("DMP_HEADER us,sequence,qw,qx,qy,qz,wx,wy,wz,wheel_l,wheel_r");
    const auto &s=samples[printed++];
    printf("DMP_DATA %lu,%lu,%.8f,%.8f,%.8f,%.8f,%.6f,%.6f,%.6f,%.5f,%.5f\n",
        (unsigned long)s.us,(unsigned long)s.sequence,s.q[0],s.q[1],s.q[2],s.q[3],
        s.rate[0],s.rate[1],s.rate[2],s.wheel[0],s.wheel[1]);
    if(printed==400) {printed=0;puts("DMP_END");__atomic_store_n(&state,0U,__ATOMIC_RELEASE);}
}
}
