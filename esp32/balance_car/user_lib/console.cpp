#include "controller/balance.h"
#include "hw/motor.h"
#include "hw/gamepad.h"
#include "hw/sensor.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "dynamic_test.h"
#include "dob_probe.h"
#include "dmp_probe.h"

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

        float wheel_position(const motor::current_info &motor, float sign)
        {
            return sign * motor.encoder_direction * motor.mechanical_angle_rad * WHEEL_RADIUS_M;
        }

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
            balance::stop();
            run = {};
            printf("END %s\n", reason);
        }

        void receive(const char *line, trial &run, int64_t now,
                     const balance::status &b, const motor::foc_info &m)
        {
            if(!strncmp(line, "DOB ", 4))
            {
                unsigned index, mode; float amp;
                if(sscanf(line+4, "%u %u %f", &index, &mode, &amp)==3 && index<2 && mode<=4 &&
                   fabsf(amp)<=(mode>=3?.60f:.30f) && (mode==0 || (!b.active && !b.recovering)) &&
                   m.ready && !m.fault.active && !current_probe::active &&
                   dob_probe::start(index,mode,amp)) puts("DOB ARMED");
                else puts("REJECTED");
                return;
            }
            if(dob_probe::busy() && !strncmp(line,"CURRENT ",8)) {puts("REJECTED");return;}
            if(dynamic_test::receive(line,now,b)) return;
            if (!strcmp(line, "STATUS"))
            {
                status(b, m);
            }
            else if (!strcmp(line, "DMP RAW"))
            {
                puts(dmp_probe::start(true) ? "DMP_BEGIN" : "REJECTED");
            }
            else if (!strcmp(line, "DMP PROBE"))
            {
                puts(dmp_probe::start() ? "DMP_BEGIN" : "REJECTED");
            }
            else if (!strcmp(line, "DMP"))
            {
                sensor::package sample{};
                sensor::get_package(sample);
                const auto &i=sample.imu;
                printf("DMP %llu %lu %u %lu %lu %lu %lu %.8f %.8f %.8f %.8f %.8f %.6f %.6f %.6f %.6f %.6f %.6f\n",
                    (unsigned long long)i.timestamp_us,(unsigned long)i.sequence,unsigned(i.fifo_bytes),
                    (unsigned long)i.fifo_resets,(unsigned long)i.bad_packets,
                    (unsigned long)i.empty_reads,(unsigned long)i.dropped_packets,i.quaternion_norm,
                    i.quaternion[0],i.quaternion[1],i.quaternion[2],i.quaternion[3],
                    i.angle[0],i.angle[1],i.angle[2],i.gyro[0],i.gyro[1],i.gyro[2]);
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
                dynamic_test::run={};
                stop(run, "stopped");
            }
            else if (!strcmp(line, "ABORT"))
            {
                motor::emergency_stop();
                dynamic_test::run={};
                stop(run, "aborted");
            }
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
        }

        void advance(trial &run, int64_t now, const balance::status &b, const motor::foc_info &m)
        {
            dmp_probe::report();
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

        void task(void *)
        {
            fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);
            setvbuf(stdout, nullptr, _IONBF, 0);
            trial run;
            char line[160]; // Eight full-precision LQI gains plus the command.
            unsigned used = 0;
            TickType_t tick = xTaskGetTickCount();
            while (true)
            {
                balance::status b{};
                motor::foc_info m{};
                balance::get_status(b);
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
                advance(run, now, b, m);
                dynamic_test::advance(now,b,m);
                if(dynamic_test::run.kind<0) dob_probe::report();
                // Large diagnostic output must not cause a burst of overdue console ticks.
                if(xTaskDelayUntil(&tick,pdMS_TO_TICKS(20))==pdFALSE) {
                    tick=xTaskGetTickCount();
                    vTaskDelay(1);
                }
            }
        }
    }

    void init()
    {
        xTaskCreatePinnedToCore(task, "balance_console", 4096, nullptr, 2, nullptr, 0);
    }
}
