#pragma once
#include "servo.h"
#include "timing.h"
#include "hw/sensor.h"
#include "esp_cpu.h"
#include <array>
#include <algorithm>
#include <cmath>

namespace bench
{
    // 只有实验固件链接这组 Flash 系数。连续读取和片内 DRAM 原地更新。
    constexpr auto weights = []
    {
        std::array<float, 16384> data{};
        for(unsigned i = 0; i < data.size(); ++i)
            data[i] = 0.95f + 0.0001f * ((i * 37) % 401);
        return data;
    }();

    struct Work
    {
        float *data;
        unsigned size, cursor = 0, flash = 0;
        bool mixed;
        __attribute__((noinline)) void block()
        {
            auto *x = data + cursor;
            auto *w = mixed ? weights.data() + flash : data;
            for(int i = 0; i < 128; ++i)
                x[i] = x[i] * .875f + w[i] * .125f;
            cursor += 128;
            if(cursor == size)
                cursor = 0;
            flash = (flash + 128) & 16383;
        }
    };
    struct Trial
    {
        unsigned hz, us, kib, ms, mixed, mask;
        float amp, frequency;
    };
    inline Trial trial;
    inline TaskHandle_t task;
    inline unsigned busy = 0, cancel = 0;
    inline void tick(void *)
    {
        xTaskNotifyGive(task);
    }

    inline void run(void *)
    {
        esp_timer_handle_t timer;
        esp_timer_create_args_t args{};
        args.callback = tick;
        args.name = "load";
        ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
        while(true)
        {
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            const auto t = trial;
            Work w{};
            w.mixed = t.mixed;
            w.size = t.kib * 256;
            w.data = (float *)heap_caps_malloc(w.size * sizeof(float), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            if(!w.data)
            {
                printf("LOAD oom %u\n", t.kib);
                __atomic_store_n(&busy, 0U, __ATOMIC_RELEASE);
                continue;
            }
            for(unsigned i = 0; i < w.size; ++i)
                w.data[i] = float(i % 31) / 31.f;
            unsigned base = ~0u;
            // 每组固定 block 数，取最短的无抢占整段作为校准值，不把中断计入工作量。
            for(int repeat = 0; repeat < 6; ++repeat)
            {
                unsigned begin = esp_cpu_get_cycle_count();
                for(int i = 0; i < 128; ++i)
                    w.block();
                base = std::min(base, unsigned(esp_cpu_get_cycle_count() - begin));
            }
            unsigned blocks = (t.us * 240 * 128 + base / 2) / base;
            unsigned period = 1000000 / t.hz, elapsed = 0, done = 0, missed = 0, skipped = 0;
            uint64_t total = 0;
            unsigned longest = 0, worst = 0, max_gap = 0, max_age = 0;
            float speed = 0, min_bus = 20, max_bus = 0;
            servo::State state{};
            auto epoch = esp_timer_get_time(), prev = epoch;
            ESP_ERROR_CHECK(esp_timer_start_periodic(timer, period));
            while(elapsed < t.ms * 1000 && !__atomic_load_n(&cancel, __ATOMIC_ACQUIRE))
            {
                auto n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
                elapsed += period * n;
                skipped += n - 1;
                if(!servo::read(state))
                    break;
                auto begin = esp_timer_get_time();
                for(unsigned j = 0; j < blocks; ++j)
                    w.block();
                const unsigned cost = esp_timer_get_time() - begin;
                total += cost;
                longest = std::max(longest, cost);
                const float value = t.amp * sinf(6.28318530718f * t.frequency * (elapsed * 1.e-6f));
                if(__atomic_load_n(&cancel, __ATOMIC_ACQUIRE) ||
                   !servo::publish(t.mask & 1 ? value : 0.f, t.mask & 2 ? value : 0.f))
                    break;
                const auto now = esp_timer_get_time();
                unsigned latency = now - epoch - elapsed;
                worst = std::max(worst, latency);
                max_gap = std::max(max_gap, unsigned(now - prev));
                max_age = std::max(max_age, unsigned(now - state.imu_us));
                if(latency >= period)
                    ++missed;
                prev = now;
                ++done;
                for(const auto &wheel : state.wheel)
                    speed = std::max(speed, fabsf(wheel.speed_rad_s));
                min_bus = std::min(min_bus, state.bus_V);
                max_bus = std::max(max_bus, state.bus_V);
            }
            ESP_ERROR_CHECK(esp_timer_stop(timer));
            ulTaskNotifyTake(pdTRUE, 0);
            servo::stop();
            const auto caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
            printf("LOAD %u %u %u %u %u %u %.3f %.2f %u %u %u %u %u %.2f %u %u %u %u %.2f %.3f %.3f %u %u "
                   "%.6g\n",
                   t.hz, t.us, t.kib, t.ms, t.mixed, t.mask, t.amp, t.frequency, base, blocks, done, missed,
                   skipped, done ? float(total) / done : 0.f, longest, worst, max_gap, max_age, speed,
                   min_bus, max_bus, heap_caps_get_free_size(caps), heap_caps_get_largest_free_block(caps),
                   w.data[w.cursor]);
            free(w.data);
            __atomic_store_n(&busy, 0U, __ATOMIC_RELEASE);
        }
    }

    inline bool receive(const char *line)
    {
        if(!strcmp(line, "STOP"))
        {
            __atomic_store_n(&cancel, 1U, __ATOMIC_RELEASE);
            servo::stop();
            puts("END stopped");
            return true;
        }
        unsigned hz, dlpf;
        if(sscanf(line, "IMU %u %u", &hz, &dlpf) == 2 && hz >= 200 && hz <= 1000 && dlpf <= 2)
        {
            __atomic_store_n(&sensor::setting, ((1000000 / hz) << 8) | dlpf, __ATOMIC_RELEASE);
            vTaskDelay(pdMS_TO_TICKS(150));
            printf("IMU %u %u %u\n", hz, dlpf, sensor::setting);
            return true;
        }
        if(!strcmp(line, "STEP"))
        {
            timing::captured[0] = timing::captured[1] = 0;
            __atomic_store_n(&timing::step, unsigned(esp_timer_get_time()), __ATOMIC_RELEASE);
            vTaskDelay(pdMS_TO_TICKS(40));
            __atomic_store_n(&timing::step, 0U, __ATOMIC_RELEASE);
            for(int i = 0; i < 2; ++i)
                for(unsigned j = 0; j < timing::captured[i]; ++j)
                {
                    const auto &p = timing::points[i][j];
                    printf("POINT %d %u %.2f %.5f %.5f %.4f\n", i, p.us, p.target, p.id, p.iq, p.speed);
                }
            puts("END step");
            return true;
        }
        if(strncmp(line, "LOAD ", 5))
            return false;
        Trial t{};
        servo::State state{};
        if(!__atomic_load_n(&busy, __ATOMIC_ACQUIRE) &&
           sscanf(line + 5, "%u %u %u %u %u %u %f %f", &t.hz, &t.us, &t.kib, &t.ms, &t.mixed, &t.mask, &t.amp,
                  &t.frequency) == 8 &&
           t.hz >= 100 && t.hz <= 500 && t.us <= 10000 && t.kib && t.kib <= 256 && fabsf(t.amp) <= 6.f &&
           t.frequency > 0 && servo::read(state))
        {
            trial = t;
            __atomic_store_n(&busy, 1U, __ATOMIC_RELEASE);
            __atomic_store_n(&cancel, 0U, __ATOMIC_RELEASE);
            xTaskNotifyGive(task);
        }
        else
            puts("REJECTED");
        return true;
    }
} // namespace bench
