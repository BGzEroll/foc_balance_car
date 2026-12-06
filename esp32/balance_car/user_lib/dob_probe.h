#pragma once
#include "sdkconfig.h"
#if CONFIG_BALANCE_DIAGNOSTICS
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Short, RAM-buffered encoder traces. UART output happens only after acquisition.
namespace dob_probe {
struct Sample { uint32_t us; float angle, iq, speed, disturbance; };
constexpr unsigned CAPACITY=3600, DURATION_US=450000;
inline Sample *samples=nullptr;
inline uint32_t state=0, cancelled=0; // 0 idle, 1 requested, 2 sampling, 3 complete
inline unsigned motor=0, kind=0, count=0, began=0, printed=0;
inline float amplitude=0;
inline bool busy() { return __atomic_load_n(&state,__ATOMIC_ACQUIRE)!=0; }
inline void cancel() { __atomic_store_n(&cancelled,1U,__ATOMIC_RELEASE); }
inline bool start(unsigned index,unsigned mode,float amp) {
    if(busy())return false;
    samples=static_cast<Sample *>(malloc(CAPACITY*sizeof(Sample)));
    if(!samples)return false;
    motor=index;kind=mode;amplitude=amp;count=0;printed=0;
    __atomic_store_n(&cancelled,0U,__ATOMIC_RELEASE);
    __atomic_store_n(&state,1U,__ATOMIC_RELEASE);return true;
}
inline float excitation(unsigned index,unsigned now) {
    if(__atomic_load_n(&state,__ATOMIC_ACQUIRE)!=2 || index!=motor ||
       __atomic_load_n(&cancelled,__ATOMIC_ACQUIRE))return 0;
    const unsigned t=now-began;
    if(t>=DURATION_US || kind==0)return 0;
    if(kind==1)return t>=50000 && t<150000 ? amplitude :
                      t>=250000 && t<350000 ? -amplitude : 0;
    const float x=t*1.e-6f;
    if(kind>=3) return amplitude*sinf(6.28318530718f*(kind==3?25.f:40.f)*x);
    return amplitude*.25f*(sinf(6.28318530718f*10*x)+sinf(6.28318530718f*25*x)+
                          sinf(6.28318530718f*55*x)+sinf(6.28318530718f*100*x));
}
inline void capture(unsigned index,unsigned now,float angle,float iq,float speed,float disturbance) {
    unsigned s=__atomic_load_n(&state,__ATOMIC_ACQUIRE);
    if((s!=1 && s!=2)||index!=motor)return;
    if(s==1) {began=now;__atomic_store_n(&state,2U,__ATOMIC_RELEASE);}
    if(now-began>=DURATION_US || count==CAPACITY ||
       __atomic_load_n(&cancelled,__ATOMIC_ACQUIRE) || (kind!=0 && fabsf(speed)>25.f)) {
        __atomic_store_n(&state,3U,__ATOMIC_RELEASE);return;
    }
    samples[count++]={now-began,angle,iq,speed,disturbance};
}
inline void report() {
    if(__atomic_load_n(&state,__ATOMIC_ACQUIRE)!=3)return;
    if(printed==0) {
        printf("DOB_BEGIN %u %u %.4f %u\n",motor,kind,amplitude,count);
        puts("DOB_HEADER us,angle,iq,speed,disturbance");
    }
    for(unsigned n=0;n<8 && printed<count;++n) {
        const auto &s=samples[printed++];
        printf("DOB_DATA %lu,%.7f,%.5f,%.6f,%.6f\n",(unsigned long)s.us,s.angle,s.iq,s.speed,s.disturbance);
    }
    if(printed<count) return;
    free(samples);samples=nullptr;
    puts("DOB_END");__atomic_store_n(&state,0U,__ATOMIC_RELEASE);
}
}

#else
namespace dob_probe {
inline bool busy() { return false; }
inline void cancel() {}
inline float excitation(unsigned, unsigned) { return 0; }
inline void capture(unsigned, unsigned, float, float, float, float) {}
}
#endif
