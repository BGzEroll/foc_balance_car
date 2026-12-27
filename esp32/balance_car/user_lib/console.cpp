#include "controller/balance.h"
#include "hw/motor.h"
#include "hw/gamepad.h"

#include <cmath>
#include <initializer_list>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

#include "esp_timer.h"
#include "esp_intr_alloc.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef FOC_BENCH
#include "bench.h"
#include "dynamic_test.h"
#endif
#include "servo.h"

namespace console
{
    namespace
    {
        constexpr float WHEEL_RADIUS_M = 0.0325f;
        constexpr float MAX_SPEED_M_S = 0.36f;

        struct trial
        {
            unsigned still_ms = 0;
            unsigned drive_ms = 0;
            unsigned turn_ms = 0;
            float speed = 0.0f;
            float turn = 0.0f;
            int64_t requested_us = 0;
            int64_t began_us = 0;
            float initial_position = 0.0f;
            float initial_yaw = 0.0f;
            bool motion_started = false;
            float origin_m[2] = {};
        };

#ifndef DIRECT_IQ
        float wheel_position(const motor::current_info &motor, float sign)
        {
            return sign * motor.encoder_direction * motor.mechanical_angle_rad * WHEEL_RADIUS_M;
        }

#endif
        void status(const balance::status &b, const motor::foc_info &m)
        {
            printf("STATUS %d %d %u %.3f %.5f %.5f %.5f %u %u %lu %.5f %.5f %.5f %.5f\n", m.ready, b.active,
                unsigned(m.fault.code), m.bus_voltage_V, b.measured.pitch_rad, b.measured.speed_m_s,
                b.measured.yaw_rad, m.fault.motor_index, unsigned(m.fault.source),
                static_cast<unsigned long>(m.fault.detail_us), m.alignment_error_rad[0],
                m.alignment_error_rad[1], m.alignment_peak_rad[0], m.alignment_peak_rad[1]);
        }

        void stop(trial &run, const char *reason)
        {
#ifdef DIRECT_IQ
            servo::stop();
#else
            balance::stop();
#endif
            run = {};
            printf("END %s\n", reason);
        }

        void receive(const char *line, trial &run, int64_t now,
                     const balance::status &b, const motor::foc_info &m)
        {
#ifdef FOC_BENCH
            if(bench::receive(line))return;
#endif
            if(!strcmp(line,"SYNC")) {
                int lo=4000, hi=-4000, sum=0;
                unsigned counts[65]={};
                for(int i=0;i<2048;++i){
                    int e=motor::phase_error_ticks();
                    if(e<lo)lo=e;
                    if(e>hi)hi=e;
                    sum+=e;
                    if(e>=-32 && e<=32)++counts[e+32];
                }
                printf("PHSTAT %d %d %d",lo,hi,sum);
                for(unsigned i=0;i<65;++i)if(counts[i])printf(" %d=%u",int(i)-32,counts[i]);
                puts("");
                return;
            }
            if(!strcmp(line,"RES")) {
                constexpr auto caps=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
                printf("HEAP %u %u %u\n",heap_caps_get_free_size(caps),heap_caps_get_minimum_free_size(caps),heap_caps_get_largest_free_block(caps));
                for(auto name:{"motor_control","balance_control","gamepad","nimble_host","estimate","load","balance_console"}) {
                    auto h=xTaskGetHandle(name);
                    if(h)printf("STACK %s %u\n",name,unsigned(uxTaskGetStackHighWaterMark(h)));
                }
                esp_intr_dump(stdout);
                return;
            }
#ifdef FOC_BENCH
            if(dynamic_test::receive(line,now))return;
#endif
#ifdef DIRECT_IQ
            if(!strcmp(line,"STATE"))
            {
                servo::State state{};
                bool ok=servo::read(state);
                printf("STATE %d %llu %llu %.5f %.5f %.5f %.5f %.3f\n",ok,state.timestamp_us,state.imu_us,
                    state.wheel[0].iq_A,state.wheel[1].iq_A,state.wheel[0].speed_rad_s,state.wheel[1].speed_rad_s,state.bus_V);
                return;
            }
#endif
            if(!strcmp(line,"OUTPUT"))
            {
                printf("OUTPUT forced_low=%d command_us=%llu sequence=%lu\n",
                    motor::outputs_forced_low(),m.command_us,(unsigned long)m.command_sequence);
            }
            else if (!strcmp(line, "STATUS"))
            {
                status(b, m);
            }
            else if (!strcmp(line, "PAD"))
            {
                gamepad::state pad{};
                gamepad::get_state(pad);
                printf("PAD connected=%d age_ms=%lld forward=%.3f turn=%.3f buttons=%02x neutral=%d\n",
                    pad.connected, pad.received_us ? (esp_timer_get_time() - static_cast<int64_t>(pad.received_us)) / 1000 : -1LL,
                    pad.forward, pad.turn, unsigned(pad.buttons), pad.neutral_seen);
            }
            else if (!strcmp(line, "STOP"))
            {
                stop(run,"stopped");
            }
            else if (!strcmp(line, "ABORT"))
            {
                motor::emergency_stop();
                stop(run, "aborted");
            }
#ifndef DIRECT_IQ
            else if (!strcmp(line, "START") || !strcmp(line, "LIFT"))
            {
                const bool idle = !run.requested_us && !b.active && !b.recovering;
                puts(idle && balance::start(line[0] == 'L') ? "ARMING" : "REJECTED");
            }
            else if (!run.requested_us && b.active)
            {
                float travel, turn;
                if (sscanf(line, "POSE %f %f", &travel, &turn) == 2 &&
                    fabsf(travel) <= 0.25f && fabsf(turn) <= 1.60f)
                {
                    balance::reference target{};
                    target.position_m = b.controller.distance_m + travel;
                    target.yaw_rad = b.measured.yaw_rad + turn;
                    puts(balance::set_reference(target) ? "POSE ACCEPTED" : "REJECTED");
                }
            }
            else if (!run.requested_us && !b.active)
            {
                float jog_forward, jog_yaw;
                unsigned jog_ms;
                if (sscanf(line, "JOG %f %f %u", &jog_forward, &jog_yaw, &jog_ms) == 3)
                {
                    puts(balance::jog(jog_forward, jog_yaw, jog_ms) ? "JOGGING" : "REJECTED");
                    return;
                }

                trial next;
                if (sscanf(line, "RUN %u %f %u %f %u", &next.still_ms, &next.speed,
                           &next.drive_ms, &next.turn, &next.turn_ms) == 5 &&
                    next.still_ms <= 120000 && next.drive_ms <= 800 && next.turn_ms <= 600 &&
                    fabsf(next.speed) <= 0.25f && fabsf(next.turn) <= 0.65f && balance::start(true))
                {
                    next.requested_us = now;
                    run = next;
                    puts("ARMING");
                }
                else
                {
                    puts("REJECTED");
                }
            }
#endif
        }

#ifndef DIRECT_IQ
        void advance(trial &run, int64_t now, const balance::status &b, const motor::foc_info &m)
        {
            if (!run.requested_us)
                return;

            if (m.fault.active)
            {
                status(b, m);
                stop(run, "motor_fault");
                return;
            }

            const float wheel_m[2] = {wheel_position(m.current[0], -1.0f), wheel_position(m.current[1], 1.0f)};
            if (!run.began_us)
            {
                if (!b.active)
                {
                    if (b.recovering)
                    {
                        printf("LIFT %lld %.4f %.4f %.4f %.3f %.3f %.3f %.3f %.3f %.4f %.4f\n",
                            (now - run.requested_us) / 1000, b.measured.pitch_rad,
                            b.measured.pitch_rate_rad_s, b.measured.speed_m_s,
                            b.command.current_A[0], b.command.current_A[1], m.current[0].iq_A,
                            m.current[1].iq_A, b.measured.yaw_rate_rad_s, wheel_m[0], wheel_m[1]);
                    }
                    if (now - run.requested_us > 3000000)
                    {
                        status(b, m);
                        stop(run, "arm_timeout");
                    }
                    return;
                }
                run.began_us = now;
                run.initial_position = b.controller.distance_m;
                run.initial_yaw = b.measured.yaw_rad;
                run.origin_m[0] = wheel_m[0];
                run.origin_m[1] = wheel_m[1];
                puts("BEGIN ms,phase,ref_speed,ref_yaw_rate,speed,distance,pitch,yaw,yaw_rate,"
                     "wheel_l,wheel_r,cmd_l,cmd_r,iq_l,iq_r,position_integral,yaw_integral,saturated");
            }

            const float left = wheel_m[0] - run.origin_m[0];
            const float right = wheel_m[1] - run.origin_m[1];
            const unsigned ms = (now - run.began_us) / 1000;
            const float speed_limit = ms < 900 ? 1.20f : MAX_SPEED_M_S;
            if (!b.active || fabsf(b.measured.speed_m_s) > speed_limit ||
                fabsf(left) > 0.28f || fabsf(right) > 0.28f)
            {
                status(b, m);
                stop(run, "motion_limit");
                return;
            }

            const unsigned motion_ms = ms > run.still_ms ? ms - run.still_ms : 0;
            const unsigned turn_start = run.drive_ms + 2500;
            if (motion_ms >= turn_start + run.turn_ms + 2500)
            {
                run = {};
                puts("END complete_holding");
                return;
            }

            balance::reference command{};
            if (motion_ms && !run.motion_started)
            {
                run.initial_position = b.controller.distance_m;
                run.initial_yaw = b.measured.yaw_rad;
                run.motion_started = true;
            }
            command.position_m = run.initial_position + run.speed * fminf(motion_ms, run.drive_ms) * 0.001f;
            command.yaw_rad = run.initial_yaw;
            unsigned phase = 0;
            if (motion_ms && motion_ms < run.drive_ms)
            {
                phase = 1;
                command.speed_m_s = run.speed;
            }
            else if (motion_ms >= turn_start && motion_ms < turn_start + run.turn_ms)
            {
                phase = 2;
                command.yaw_rate_rad_s = run.turn;
                command.yaw_rad = b.measured.yaw_rad;
                run.initial_yaw = b.measured.yaw_rad;
            }
            if (run.motion_started)
                balance::set_reference(command);

            printf("%u,%u,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%d\n",
                ms, phase, command.speed_m_s, command.yaw_rate_rad_s, b.measured.speed_m_s,
                b.controller.distance_m - run.initial_position, b.measured.pitch_rad, b.measured.yaw_rad,
                b.measured.yaw_rate_rad_s, left, right, b.command.current_A[0], b.command.current_A[1],
                m.current[0].iq_A, m.current[1].iq_A, b.controller.position_integral,
                b.controller.yaw_integral, b.command.saturated);
        }

#endif
        void task(void *)
        {
            fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);
            setvbuf(stdout, nullptr, _IONBF, 0);
            trial run;
            char line[160];
            unsigned used = 0;
            TickType_t tick = xTaskGetTickCount();
            while (true)
            {
                balance::status b{};
                motor::foc_info m{};
#ifndef DIRECT_IQ
                balance::get_status(b);
#endif
                motor::get_info(m);
                const auto now = esp_timer_get_time();
                char byte;
                while (read(STDIN_FILENO, &byte, 1) == 1)
                {
                    if (byte == '\n' || byte == '\r')
                    {
                        line[used] = '\0';
                        if (used)
                            receive(line, run, now, b, m);
                        used = 0;
                    }
                    else if (used < sizeof(line) - 1)
                    {
                        line[used++] = byte;
                    }
                }
#ifndef DIRECT_IQ
                advance(run, now, b, m);
#endif
#ifdef FOC_BENCH
                current_probe::report(now);
#endif
                vTaskDelayUntil(&tick, pdMS_TO_TICKS(20));
            }
        }
    }

    void init()
    {
#ifdef FOC_BENCH
        xTaskCreatePinnedToCore(bench::run,"load",4096,nullptr,3,&bench::task,0);
#endif
        xTaskCreatePinnedToCore(task, "balance_console", 4096, nullptr, 2, nullptr, 0);
    }
}
