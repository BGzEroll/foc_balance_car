#pragma once
#include <cstdint>
#include "esp_attr.h"
#include "esp_cpu.h"

// Each metric has one writer. Console stops collection before reading histograms.
namespace timing
{
    enum Metric
    {
        XFER_L,
        XFER_R,
        GAP_L,
        GAP_R,
        AGE_L,
        AGE_R,
        WAIT_L,
        WAIT_R,
        EXEC_L,
        EXEC_R,
        LATCH_L,
        LATCH_R,
        IMU_JITTER,
        WAKE,
        ATTITUDE,
        CONTROL,
        ADC_L,
        ADC_R,
        SKEW_L,
        SKEW_R,
        IRQ_L,
        IRQ_R,
        PHASE_L,
        PHASE_R,
        POST_L,
        POST_R,
        PUBLISH_L,
        PUBLISH_R,
        WRITE,
        MARGIN,
        OFFSET,
        MATH,
        COUNT
    };
    struct Wheel
    {
        unsigned band[10], bad[10], streak, longest, skipped, late[4];
    };
    inline Wheel wheel[2]{};
    struct Signal
    {
        unsigned n, changed, shift, max_duty, min_duty = 4000;
        float id2, err2, iq2, iq_sum, peak, velocity;
    };
    inline Signal sig[2]{};
    inline float gyro = 0, acc = 0, angle = 0, max_pitch = 0;
    inline unsigned imu_samples = 0, begins, duration;
    inline uint64_t isr_cycles = 0, foc_cycles = 0, poll_cycles = 0;
    inline uint64_t adc_cycles = 0, observer_cycles = 0;
    inline unsigned observer_n = 0, merged = 0;
    inline uint64_t active_poll = 0;
    inline bool handled = false;
    inline int phase_min = 4000, phase_max = -4000;
    // Core 1 单核计数，低 32 位模减；两次读取之间被 MCPWM 抢占则重取。
    inline uint32_t irq_clock = 0;
    inline unsigned task_clock()
    {
        unsigned t, irq;
        do
        {
            irq = __atomic_load_n(&irq_clock, __ATOMIC_RELAXED);
            t = esp_cpu_get_cycle_count();
        } while(irq != __atomic_load_n(&irq_clock, __ATOMIC_RELAXED));
        return t - irq;
    }
    inline unsigned loops = 0, overwritten[2]{}, deadline = 0;
    inline unsigned encoder_changes[2], sample_gap[2], max_gap[2];
    inline unsigned min_margin = 8000;
    inline float pitch_sum = 0, gyro_sum = 0, acc_sum = 0;
    struct Point
    {
        unsigned us;
        float target, id, iq, speed;
    };
    inline Point (*points)[300] = nullptr;
    inline unsigned captured[2], step;

#ifdef FOC_BENCH
    struct Profile
    {
        uint64_t cycles;
        unsigned n, worst;
    };
    inline Profile production[2]{};
    inline unsigned profile = 0;
    inline unsigned prediction = 1, floor_ticks = 1600;
#else
    constexpr unsigned prediction = 1, floor_ticks = 1600;
#endif
    inline unsigned adc_core = 99, i2c_core[2] = {99, 99};
    inline unsigned width(unsigned m)
    {
        return m >= ADC_L || (m >= WAIT_L && m <= EXEC_R) ? 1 : 4;
    }
    struct Histogram
    {
        uint64_t sum = 0;
        uint32_t n = 0, maximum = 0, bins[256] = {};
    };
    inline Histogram stats[COUNT];
#ifdef FOC_BENCH
    inline uint32_t enabled = 0;
#else
    constexpr uint32_t enabled = 0;
#endif
    inline bool measuring()
    {
#ifdef FOC_BENCH
        return __atomic_load_n(&enabled, __ATOMIC_ACQUIRE);
#else
        return false;
#endif
    }
    inline void __attribute__((always_inline)) record(unsigned metric, uint32_t us)
    {
#ifndef FOC_BENCH
        return;
#endif
        if(!__atomic_load_n(&enabled, __ATOMIC_RELAXED))
            return;
        auto &s = stats[metric];
        ++s.n;
        s.sum += us;
        if(us > s.maximum)
            s.maximum = us;
        unsigned b = us / width(metric);
        ++s.bins[b < 255 ? b : 255];
    }
} // namespace timing
