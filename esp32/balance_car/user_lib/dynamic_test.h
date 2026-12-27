#pragma once
#include "timing.h"
#include "current_probe.h"
#include "hw/sensor.h"

namespace pwm
{
    extern unsigned mode, decimation;
}
namespace dynamic_test
{
    inline unsigned quantile(const timing::Histogram &s, float fraction)
    {
        unsigned count = 0;
        for(unsigned i = 0; i < 256; ++i)
        {
            count += s.bins[i];
            if(count >= fraction * s.n)
                return i;
        }
        return 255;
    }
    inline void timing_report()
    {
        __atomic_store_n(&timing::enabled, 0U, __ATOMIC_RELEASE);
        timing::duration = esp_timer_get_time() - timing::begins;
        vTaskDelay(pdMS_TO_TICKS(2));
        const char *names[] = {"xfer_l",
                               "xfer_r",
                               "gap_l",
                               "gap_r",
                               "age_l",
                               "age_r",
                               "sample_to_compute_l",
                               "sample_to_compute_r",
                               "compute_l",
                               "compute_r",
                               "sample_to_latch_l",
                               "sample_to_latch_r",
                               "imu_jitter",
                               "imu_to_control",
                               "attitude",
                               "lqi",
                               "adc10_l",
                               "adc10_r",
                               "skew10_l",
                               "skew10_r",
                               "irq10_l",
                               "irq10_r",
                               "phase_l",
                               "phase_r",
                               "post_l",
                               "post_r",
                               "publish_l",
                               "publish_r",
                               "write10",
                               "margin",
                               "offset",
                               "math10"};
        for(unsigned i = 0; i < timing::COUNT; ++i)
        {
            const auto &s = timing::stats[i];
            unsigned w = timing::width(i);
            printf("TIMING %s %lu %.3f %u %u %u %u %lu\n", names[i], (unsigned long)s.n,
                   s.n ? float(s.sum) / s.n : 0, w * quantile(s, .50f), w * quantile(s, .99f),
                   w * quantile(s, .999f), w * quantile(s, .9999f), (unsigned long)s.maximum);
        }
    }
    inline void counters()
    {
        using namespace timing;
        printf("DIAG %llu %u\n", active_poll, merged);
        printf("COST %llu %llu %u %d %d\n", adc_cycles, observer_cycles, observer_n, phase_min, phase_max);
        printf("RT %u %llu %u %llu %llu\n", duration, isr_cycles, loops, foc_cycles, poll_cycles);
        printf("PHASE %u %u %u\n", floor_ticks, overwritten[0], overwritten[1]);
        printf("TRACE %u %u %u %u %u %u %.7g %.7g %.7g\n", deadline, min_margin, encoder_changes[0],
               encoder_changes[1], max_gap[0], max_gap[1], gyro_sum, acc_sum, pitch_sum);
        printf("SENSE %u %.7g %.7g %.7g %.7g\n", imu_samples, gyro, acc, angle, max_pitch);
        for(auto &s : sig)
            printf("SIG %u %.7g %.7g %.7g %.7g %.7g %.7g %u %u %u %u\n", s.n, s.id2, s.err2, s.iq2, s.iq_sum,
                   s.peak, s.velocity, s.changed, s.shift, s.min_duty, s.max_duty);
        printf("CORE adc=%u i2c=%u/%u\n", timing::adc_core, timing::i2c_core[0], timing::i2c_core[1]);
        for(const auto &w : timing::wheel)
        {
            printf("WHEEL skipped=%u streak=%u latch=%u/%u/%u/%u bad/total", w.skipped, w.longest, w.late[0],
                   w.late[1], w.late[2], w.late[3]);
            for(int i = 0; i < 10; i++)
                printf(" %u/%u", w.bad[i], w.band[i]);
            puts("");
        }
    }
    inline bool receive(const char *line, int64_t now)
    {
        unsigned mode, dec, pred;
        if(sscanf(line, "PHASE %u", &mode) == 1 && mode >= 1360 && mode <= 3200)
        {
            timing::floor_ticks = mode;
            printf("PHASE %u\n", mode);
            return true;
        }
        if(sscanf(line, "MODE %u %u %u", &dec, &mode, &pred) == 3 && (dec == 1 || dec == 2) && mode <= 3 &&
           pred <= 2)
        {
            pwm::decimation = dec;
            pwm::mode = mode;
            timing::prediction = pred;
            printf("MODE %u %u %u\n", dec, mode, pred);
            return true;
        }
        if(!strncmp(line, "PI ", 3))
        {
            float dl, dr, ql, qr;
            if(sscanf(line + 3, "%f %f %f %f", &dl, &dr, &ql, &qr) == 4 && dl >= .4f && dl <= 1.5f &&
               dr >= .4f && dr <= 1.5f && ql >= .4f && ql <= 1.5f && qr >= .4f && qr <= 1.5f)
            {
                current_probe::d_scale[0] = dl;
                current_probe::d_scale[1] = dr;
                current_probe::q_scale[0] = ql;
                current_probe::q_scale[1] = qr;
                puts("PI SET");
            }
            else
                puts("REJECTED");
            return true;
        }
        if(!strcmp(line, "CURRENT D") || !strcmp(line, "CURRENT Q"))
        {
            current_probe::start(line[8] == 'Q' ? 1 : 0, now);
            puts("CURRENT_BEGIN");
            return true;
        }
        if(!strncmp(line, "ENCODER ", 8))
        {
            sensor::use_retained_pointer(line[8] == '1');
            puts("ENCODER SET");
            return true;
        }
        if(!strcmp(line, "PROFILE"))
        {
            for(auto &v : timing::production)
                v = {};
            __atomic_store_n(&timing::profile, 1U, __ATOMIC_RELEASE);
            vTaskDelay(pdMS_TO_TICKS(2000));
            __atomic_store_n(&timing::profile, 0U, __ATOMIC_RELEASE);
            vTaskDelay(1);
            for(auto &v : timing::production)
                printf("FAST %u %llu %u\n", v.n, v.cycles, v.worst);
            puts("END profile");
            return true;
        }
        if(!strcmp(line, "TIMING START"))
        {
            __atomic_store_n(&timing::enabled, 0U, __ATOMIC_RELEASE);
            vTaskDelay(pdMS_TO_TICKS(2));
            for(auto &s : timing::stats)
                s = {};
            for(auto &w : timing::wheel)
                w = {};
            for(auto &v : timing::sig)
                v = {};
            timing::imu_samples = timing::loops = timing::isr_cycles = timing::foc_cycles =
                timing::poll_cycles = 0;
            timing::adc_cycles = timing::observer_cycles = timing::observer_n = timing::irq_clock = 0;
            timing::active_poll = timing::merged = 0;
            timing::phase_min = 4000;
            timing::phase_max = -4000;
            timing::gyro = timing::acc = timing::angle = timing::max_pitch = 0;
            timing::overwritten[0] = timing::overwritten[1] = timing::deadline = 0;
            timing::min_margin = 8000;
            for(int i = 0; i < 2; ++i)
                timing::encoder_changes[i] = timing::max_gap[i] = timing::sample_gap[i] = 0;
            timing::pitch_sum = timing::gyro_sum = timing::acc_sum = 0;
            timing::begins = esp_timer_get_time();
            __atomic_store_n(&timing::enabled, 1U, __ATOMIC_RELEASE);
            puts("TIMING STARTED");
            return true;
        }
        if(!strcmp(line, "TIMING END"))
        {
            timing_report();
            counters();
            return true;
        }
        return false;
    }
} // namespace dynamic_test
