#include "servo.h"
#include <cmath>
#include "hw/motor.h"
#include "hw/sensor.h"
#include "timing.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef FOC_BENCH
#include "low.h"
#endif

namespace servo
{
    namespace
    {
        portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
        State latest{};

        void estimate(void *)
        {
            uint64_t previous = 0;
            while(true)
            {
                sensor::package s{};
                motor::foc_info f{};
                if(!sensor::wait_for_imu() || !sensor::get_package(s) || !motor::get_info(f) || !f.ready ||
                   f.fault.active)
                    continue;
                const auto start = esp_timer_get_time();
                const auto stamp = s.imu.timestamp_us;
                if(previous)
                {
                    int jitter = int(stamp - previous) - sensor::imu_period_us;
                    timing::record(timing::IMU_JITTER, abs(jitter));
                }
                previous = stamp;
                timing::record(timing::WAKE, start - stamp);
                State next{};
                float angles[2];
                for(unsigned i = 0; i < 2; ++i)
                {
                    const auto &e = i ? s.right_encoder : s.left_encoder;
                    const auto &c = f.current[i];
                    const float sign = i ? 1.f : -1.f;
                    const float direction = sign * c.encoder_direction;
                    angles[i] = direction * e.angle_rad;
                    next.wheel[i] = {e.timestamp_us, c.timestamp_us, angles[i], direction * e.speed_rad_s,
                                     c.id_A,         sign * c.iq_A};
                }
                // 悬空轮速不提供地面航向约束。
                if(!sensor::update_attitude(s, angles, false, false))
                    continue;
                for(int i = 0; i < 3; ++i)
                {
                    next.attitude_rad[i] = s.imu.angle[i];
                    next.gyro_rad_s[i] = s.imu.gyro[i];
                    next.acceleration_g[i] = s.imu.acc[i];
                }
#ifdef FOC_BENCH
                if(timing::measuring())
                {
                    ++timing::imu_samples;
                    timing::gyro_sum += s.imu.gyro[1];
                    timing::acc_sum += s.imu.acc[0];
                    timing::pitch_sum += s.imu.angle[1];
                    timing::gyro += s.imu.gyro[1] * s.imu.gyro[1];
                    timing::acc += s.imu.acc[0] * s.imu.acc[0];
                    timing::angle += s.imu.angle[1] * s.imu.angle[1];
                    timing::max_pitch = fmaxf(timing::max_pitch, fabsf(s.imu.angle[1]));
                }
#endif
                next.command_us = f.command_us;
                next.command_sequence = f.command_sequence;
                next.bus_V = f.bus_voltage_V;
                next.bus_us = f.bus_timestamp_us;
                next.imu_us = stamp;
#ifdef FOC_BENCH
                next.estimate_us = start;
#endif
                next.timestamp_us = esp_timer_get_time();
                timing::record(timing::ATTITUDE, next.timestamp_us - start);
                portENTER_CRITICAL(&lock);
                latest = next;
                portEXIT_CRITICAL(&lock);
#ifdef FOC_BENCH
                if(auto t = __atomic_load_n(&low::subscriber, __ATOMIC_ACQUIRE))
                    xTaskNotifyGive(t);
#endif
            }
        }
    } // namespace

    bool init()
    {
        return xTaskCreatePinnedToCore(estimate, "estimate", 6144, nullptr, 5, nullptr, 0) == pdPASS;
    }

    bool read(State &state)
    {
        portENTER_CRITICAL(&lock);
        state = latest;
        portEXIT_CRITICAL(&lock);
        return state.imu_us && esp_timer_get_time() - state.imu_us <= 20000;
    }

    bool publish(float left_A, float right_A)
    {
        return motor::set_iq(left_A, right_A);
    }

    void stop()
    {
        motor::release_iq();
    }
} // namespace servo
