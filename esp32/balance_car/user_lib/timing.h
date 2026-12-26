#pragma once
#include <cstdint>
#include "esp_attr.h"

// Each metric has one writer. Console stops collection before reading histograms.
namespace timing {
enum Metric { XFER_L, XFER_R, GAP_L, GAP_R, AGE_L, AGE_R,
              WAIT_L, WAIT_R, EXEC_L, EXEC_R, LATCH_L, LATCH_R,
              IMU_JITTER, WAKE, ATTITUDE, CONTROL, ADC_L,ADC_R,SKEW_L,SKEW_R,IRQ_L,IRQ_R,PHASE_L,PHASE_R,
              POST_L,POST_R,PUBLISH_L,PUBLISH_R,WRITE,MARGIN,OFFSET,COUNT };
struct Wheel { unsigned band[10],bad[10],streak,longest,skipped,late[4]; };
inline Wheel wheel[2]{};
inline unsigned adc_core=99,i2c_core[2]={99,99};
inline unsigned width(unsigned m) {return m>=ADC_L || (m>=WAIT_L && m<=EXEC_R) ? 1:4;}
struct Histogram { uint32_t n=0, sum=0, maximum=0, bins[256]={}; };
inline Histogram stats[COUNT];
inline uint32_t enabled=0;
inline void IRAM_ATTR record(unsigned metric, uint32_t us) {
    if (!__atomic_load_n(&enabled, __ATOMIC_RELAXED)) return;
    auto &s=stats[metric]; ++s.n; s.sum+=us;
    if (us>s.maximum) s.maximum=us;
    unsigned b=us/width(metric); ++s.bins[b<255?b:255];
}
}
