#pragma once
#include "servo.h"
#include "hw/motor.h"
#include "low.h"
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
        unsigned wave, stride;
        float left, right;
    };
    inline Trial trial;
    inline TaskHandle_t task;
    inline unsigned busy = 0, cancel = 0;
    inline void tick(void *)
    {
        xTaskNotifyGive(task);
    }

    // LAB 只生成电流请求，速度斜坡只在此实验调用方中闭合。
    inline float stimulus(const Trial &t, unsigned i, unsigned elapsed, const servo::State &s, float start,
                          float &goal)
    {
        const float a = i ? t.right : t.left;
        const float seconds = elapsed * 1.e-6f;
        const float phase = seconds * t.frequency;
        const float u = phase - int(phase);
        switch(t.wave)
        {
        case 13:
        case 1:
            return elapsed >= 80000 && elapsed < 180000 ? a : 0;
        case 2:
            return u < .5f ? a : -a;
        case 3:
            return a * (1.f - 4.f * fabsf(u - .5f));
        case 4:
        case 5:
        {
            const float v = t.wave == 4 ? a : (u < .5f ? a : -a);
            goal += v / t.hz;
            const auto &w = s.wheel[i];
            return a == 0 ? 0
                          : std::clamp(4.f * (goal - (w.angle_rad - start)) + .14f * (v - w.speed_rad_s),
                                       -.8f, .8f);
        }
        case 6:
        { // 每档 80 ms 小阶跃，加等待段，逐档交替正负
            constexpr float levels[] = {.02f, .05f, .08f, .10f, .15f, .20f, .25f, .30f, .40f};
            unsigned n = elapsed / 300000, local = elapsed % 300000;
            return local >= 60000 && local < 140000 ? a * levels[(n / 2) % 9] * (n % 2 ? -1.f : 1.f) : 0;
        }
        case 16:
        {
            // 每个脉冲之前释放 460 ms，起始位置由实测原码给出。
            const unsigned local = elapsed % 550000;
            return local >= 340000 && local < 430000 ? a : 0.f;
        }
        case 7:
        { // 斜坡寻找突破电流，留出停止回落段
            unsigned n = elapsed / 650000, local = elapsed % 650000;
            return local >= 60000 && local < 310000 ? a * (n % 2 ? -1.f : 1.f) * (local - 60000) / 250000.f
                                                    : 0;
        }
        case 9:
            return elapsed >= 40000 && elapsed < 140000 ? a : 0;
        case 10:
            return elapsed < 40000 ? 0 : elapsed < 160000 ? a : elapsed < 240000 ? 1.e-5f : 0;
        default:
            return a * sinf(6.28318530718f * phase);
        }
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
            free(low::memory);
            low::memory = nullptr;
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
            servo::read(state);
            const float angles[2] = {state.wheel[0].angle_rad, state.wheel[1].angle_rad};
            float goals[2] = {};
            const bool sync = t.wave == 15;
            const bool trace = t.wave == 11 || sync;
            if(trace)
            {
                motor::foc_info info{};
                motor::get_info(info);
                low::base_seq = info.command_sequence;
            }
            unsigned type = t.wave == 9 ? 2 : trace ? 3 : t.wave == 4 && t.ms > 6000 ? 4 : 1;
            if(t.wave == 14)
                type = 7;
            low::force_b = t.wave == 14 && t.frequency == 2;
            if(!low::prepare(t.ms, trace ? 1 : t.stride, type, trace ? t.hz : t.left == 0))
            {
                puts("ALLOC_FAIL");
                free(w.data);
                __atomic_store_n(&busy, 0U, __ATOMIC_RELEASE);
                continue;
            }
            low::continuous = t.wave == 13;
            auto epoch = esp_timer_get_time(), prev = epoch;
            if(sync)
                __atomic_store_n(&low::subscriber, task, __ATOMIC_RELEASE);
            else
                ESP_ERROR_CHECK(esp_timer_start_periodic(timer, period));
            while(elapsed < t.ms * 1000 && !__atomic_load_n(&cancel, __ATOMIC_ACQUIRE))
            {
                auto n = ulTaskNotifyTake(pdTRUE, sync ? pdMS_TO_TICKS(20) : portMAX_DELAY);
                if(!n)
                    break;
                elapsed += period * n;
                skipped += n - 1;
                const auto read_us = esp_timer_get_time();
                if(!servo::read(state))
                    break;
                auto begin = esp_timer_get_time();
                for(unsigned j = 0; j < blocks; ++j)
                    w.block();
                const unsigned cost = esp_timer_get_time() - begin;
                total += cost;
                longest = std::max(longest, cost);
                float request[2];
                if(trace)
                {
                    auto &p = reinterpret_cast<low::Path *>(low::memory)[done];
                    request[0] = p.target[0] = done % 2 ? t.left : -t.left;
                    request[1] = p.target[1] = done % 2 ? t.right : -t.right;
                    p.imu = state.imu_us;
                    p.estimate = state.estimate_us;
                    p.state = state.timestamp_us;
                    p.encoder[0] = state.wheel[0].encoder_us;
                    p.encoder[1] = state.wheel[1].encoder_us;
                    p.read = read_us;
                    p.begin = begin;
                    p.end = begin + cost;
                    low::commands = done + 1;
                }
                else
                    for(unsigned i = 0; i < 2; ++i)
                        request[i] = stimulus(t, i, elapsed, state, angles[i], goals[i]);
                if(__atomic_load_n(&cancel, __ATOMIC_ACQUIRE) || !servo::publish(request[0], request[1]))
                    break;
                const auto now = esp_timer_get_time();
                unsigned latency = sync ? now - state.timestamp_us : now - epoch - elapsed;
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
            if(sync)
                __atomic_store_n(&low::subscriber, TaskHandle_t(nullptr), __ATOMIC_RELEASE);
            else
                ESP_ERROR_CHECK(esp_timer_stop(timer));
            ulTaskNotifyTake(pdTRUE, 0);
            low::continuous = 0;
            if(trace)
                vTaskDelay(2);
            servo::stop();
            low::finish();
            low::force_b = false;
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
            timing::points = static_cast<timing::Point(*)[300]>(malloc(600 * sizeof(timing::Point)));
            if(!timing::points)
            {
                puts("ALLOC_FAIL");
                return true;
            }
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
            free(timing::points);
            timing::points = nullptr;
            puts("END step");
            return true;
        }
        if(!strncmp(line, "MAP ", 4) || !strncmp(line, "STATIC ", 7))
            return low::offline(line);
        if(!strcmp(line, "LOSS") && !busy)
        {
            if(servo::publish(.08f, -.08f))
            {
                vTaskDelay(40);
                motor::foc_info info{};
                motor::get_info(info);
                printf("LOSS %u %lld %d\n", unsigned(info.fault.code),
                       static_cast<long long>(info.fault.timestamp_us - info.command_us),
                       motor::outputs_forced_low());
            }
            return true;
        }
        if(!strcmp(line, "FETCH") && low::memory)
        {
            low::fetch();
            return true;
        }
        if(!strcmp(line, "IDENT"))
        {
            auto *d = esp_app_get_description();
            printf("IDENT LAB1 %s ", d->version);
            for(auto b : d->app_elf_sha256)
                printf("%02x", b);
            printf(" dir=%d,%d\n", low::direction[0], low::direction[1]);
            return true;
        }
        if(!strncmp(line, "DOB ", 4) && !busy)
        {
            dob::Parameters p;
            if(sscanf(line + 4, "%f %f %f %f %f %f", &p.gain, &p.limit_A, &p.quiet_hz, &p.moving_hz,
                      &p.transition, &p.b0) == 6 &&
               p.gain >= 0 && p.gain < 1 && p.limit_A >= 0 && p.b0 > 0 && p.transition > 0)
            {
                low::next = p;
                __atomic_store_n(&low::setting, 1U, __ATOMIC_RELEASE);
                while(__atomic_load_n(&low::setting, __ATOMIC_ACQUIRE))
                    vTaskDelay(1);
                printf("DOB %.4f %.4f %.2f %.2f %.2f %.2f\n", p.gain, p.limit_A, p.quiet_hz, p.moving_hz,
                       p.transition, p.b0);
            }
            else
                puts("REJECTED");
            return true;
        }
        if(!strncmp(line, "LAB ", 4))
        {
            Trial t{};
            servo::State state{};
            if(!busy &&
               sscanf(line + 4, "%u %f %f %f %u %u %u %u %u %u", &t.wave, &t.left, &t.right, &t.frequency,
                      &t.ms, &t.stride, &t.hz, &t.us, &t.kib, &t.mixed) == 10 &&
               t.hz >= 100 && t.hz <= 500 && t.kib && t.kib <= 256 && t.ms > 0 && t.ms <= 300000 &&
               t.us <= 10000 && (t.wave != 15 || t.hz == 200) && servo::read(state))
            {
                t.mask = (t.left != 0) + 2 * (t.right != 0);
                t.amp = t.left;
                trial = t;
                __atomic_store_n(&busy, 1U, __ATOMIC_RELEASE);
                __atomic_store_n(&cancel, 0U, __ATOMIC_RELEASE);
                xTaskNotifyGive(task);
            }
            else
                puts("REJECTED");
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
            t.left = t.mask & 1 ? t.amp : 0;
            t.right = t.mask & 2 ? t.amp : 0;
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
