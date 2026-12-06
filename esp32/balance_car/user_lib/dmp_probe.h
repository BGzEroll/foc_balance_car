#pragma once
#include "sdkconfig.h"
#include "hw/sensor.h"
#if CONFIG_BALANCE_DIAGNOSTICS
#include <cstdio>

// Two seconds at the native DMP rate; print only after acquisition completes.
namespace dmp_probe {
struct Sample { uint32_t us, sequence; float q[4], rate[3], wheel[2]; uint32_t raw_us; float raw[3]; };
inline Sample samples[400];
inline uint32_t state=0; // 0 idle, 1 requested, 2 recording, 3 ready
inline unsigned captured=0, printed=0;
inline bool include_raw=false;
inline uint32_t raw_us=0;
inline float raw_rate[3]={};
inline bool start(bool raw=false) {
    if(__atomic_load_n(&state,__ATOMIC_ACQUIRE)!=0) return false;
    include_raw=raw;
    __atomic_store_n(&state,1U,__ATOMIC_RELEASE);
    return true;
}
inline bool needs_raw() {
    const auto current=__atomic_load_n(&state,__ATOMIC_ACQUIRE);
    return (current==1 || current==2) && include_raw;
}
inline void raw_sample(uint64_t now, const uint8_t *bytes) {
    raw_us=uint32_t(now);
    constexpr float scale=0.01745329251994329577f/16.4f;
    for(unsigned i=0;i<3;++i) {
        const int16_t v=int16_t(uint16_t(bytes[2*i])<<8 | bytes[2*i+1]);
        raw_rate[i]=v*scale*(i<2 ? -1.f : 1.f);
    }
}
inline void record(const sensor::imu_data &imu, float left, float right) {
    const auto current=__atomic_load_n(&state,__ATOMIC_ACQUIRE);
    if(current==1) {captured=0;__atomic_store_n(&state,2U,__ATOMIC_RELAXED);}
    else if(current!=2) return;
    auto &s=samples[captured++];s.us=uint32_t(imu.timestamp_us);s.sequence=imu.sequence;
    for(unsigned i=0;i<4;++i) s.q[i]=imu.quaternion[i];
    for(unsigned i=0;i<3;++i) s.rate[i]=imu.gyro[i];
    s.wheel[0]=left;s.wheel[1]=right;
    s.raw_us=include_raw ? raw_us : 0;
    for(unsigned i=0;i<3;++i)s.raw[i]=include_raw ? raw_rate[i] : 0;
    if(captured==400) __atomic_store_n(&state,3U,__ATOMIC_RELEASE);
}
inline void report() {
    if(__atomic_load_n(&state,__ATOMIC_ACQUIRE)!=3) return;
    if(printed==0) puts("DMP_HEADER us,sequence,qw,qx,qy,qz,wx,wy,wz,wheel_l,wheel_r,raw_us,raw_wx,raw_wy,raw_wz");
    const auto &s=samples[printed++];
    printf("DMP_DATA %lu,%lu,%.8f,%.8f,%.8f,%.8f,%.6f,%.6f,%.6f,%.5f,%.5f,%lu,%.6f,%.6f,%.6f\n",
        (unsigned long)s.us,(unsigned long)s.sequence,s.q[0],s.q[1],s.q[2],s.q[3],
        s.rate[0],s.rate[1],s.rate[2],s.wheel[0],s.wheel[1],
        (unsigned long)s.raw_us,s.raw[0],s.raw[1],s.raw[2]);
    if(printed==400) {printed=0;puts("DMP_END");__atomic_store_n(&state,0U,__ATOMIC_RELEASE);}
}
}

#else
namespace dmp_probe {
inline void record(const sensor::imu_data &, float, float) {}
}
#endif
