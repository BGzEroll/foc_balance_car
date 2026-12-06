#pragma once
#include <cstdint>
#include "esp_attr.h"
#include "sdkconfig.h"

// Each metric has one writer. Console stops collection before reading histograms.
namespace timing {
enum Metric { XFER_L, XFER_R, GAP_L, GAP_R, AGE_L, AGE_R,
              WAIT_L, WAIT_R, EXEC_L, EXEC_R, LATCH_L, LATCH_R,
              IMU_JITTER, WAKE, ATTITUDE, CONTROL, IMU_COUNT, IMU_FIFO, DMP_DECODE, CONTROL_JITTER, IMU_RAW, COUNT };
#if CONFIG_BALANCE_DIAGNOSTICS
struct Histogram { uint32_t n=0, sum=0, maximum=0, bins[256]={}; };
inline Histogram stats[COUNT];
inline uint32_t enabled=0;
inline void IRAM_ATTR record(unsigned metric, uint32_t us) {
    if (!__atomic_load_n(&enabled, __ATOMIC_RELAXED)) return;
    auto &s=stats[metric]; ++s.n; s.sum+=us;
    if (us>s.maximum) s.maximum=us;
    ++s.bins[us<1020 ? us/4 : 255];
}
#else
inline void record(unsigned, uint32_t) {}
#endif
}
