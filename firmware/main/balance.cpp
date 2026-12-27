#include "balance.h"
#include "board.h"
#include "gamepad.h"
#include "motor.h"
#include "policy.h"
#include "sensor.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

namespace
{
    constexpr uint64_t imu_timeout_us = 20000;
    constexpr uint64_t gamepad_timeout_us = 300000;
    constexpr float manual_speed_m_s = .6f;
    constexpr float manual_yaw_rate_rad_s = 3.1415926536f * (2.f / 3.f);

    enum class action : uint32_t
    {
        none,
        start_from_support,
        stop
    };
    enum class phase : uint8_t
    {
        waiting,
        standby,
        rising,
        balancing,
        fault
    };
    action requested_action = action::none;

    struct session
    {
        phase mode = phase::waiting;
        uint64_t previous_imu_us = 0;
        uint64_t last_control_us = 0;
        uint64_t rise_us = 0;
        float support_rad = 0;
        policy::current held{};
        bool command_started = false;
    };

    bool fresh(uint64_t stamp, uint64_t now, uint64_t timeout)
    {
        return stamp != 0 && now >= stamp && now - stamp <= timeout;
    }

    void shutdown(session &control)
    {
        motor::emergency_stop();
        control.mode = phase::fault;
        control.held = {};
        policy::reset();
    }

    bool publish(session &control, const policy::current &current)
    {
        if(motor::set_iq(current.left_a, current.right_a))
        {
            control.command_started = true;
            return true;
        }
        shutdown(control);
        return false;
    }

    void standby(session &control)
    {
        // 第一次发布才启动电机命令看门狗。此后待机也要续发零请求。
        if(control.mode == phase::rising || control.mode == phase::balancing)
        {
            control.mode = phase::standby;
            control.held = {};
            control.last_control_us = 0;
            policy::reset();
            publish(control, {});
        }
        else if(control.command_started && control.mode == phase::standby)
        {
            publish(control, {});
        }
    }

    // IMU 轴向右、前、上。轮角是相对车身的累计角，轮程须补回车身俯仰。
    bool observe(const sensor::package &data, const float direction[2], const float wheel_angle_rad[2],
                 policy::observation &s)
    {
        const auto &angle = data.imu.angle;
        const auto &gyro = data.imu.gyro;
        const float sx = sinf(angle[0]), cx = cosf(angle[0]);
        const float sy = sinf(angle[1]), cy = cosf(angle[1]);
        const float roll = atan2f(sy, cy * cx);
        const float yaw_offset = atan2f(-sy * sx, cx);
        const float yaw = angle[2] + yaw_offset;
        const float sr = sinf(roll), cr = cosf(roll);

        s.pitch_rad = atan2f(-cy * sx, hypotf(cx, sy * sx));
        s.pitch_rate_rad_s = -cr * gyro[0] - sr * gyro[2];
        s.imu_y_rad = angle[1];
        s.gyro_y_rad_s = gyro[1];
        s.yaw_rad = atan2f(sinf(yaw), cosf(yaw));
        s.yaw_rate_rad_s = (-sr * gyro[0] + cr * gyro[2]) / fmaxf(.2f, cosf(s.pitch_rad));
        s.wheel_rad_s[0] = direction[0] * data.left_encoder.speed_rad_s;
        s.wheel_rad_s[1] = direction[1] * data.right_encoder.speed_rad_s;
        s.speed_m_s = board::wheel_radius_m * cosf(yaw_offset) *
                      ((s.wheel_rad_s[0] + s.wheel_rad_s[1]) * .5f - gyro[0]);
        s.position_m =
            board::wheel_radius_m * (.5f * (wheel_angle_rad[0] + wheel_angle_rad[1]) + s.pitch_rad);
        return isfinite(s.pitch_rad) && isfinite(s.pitch_rate_rad_s) && isfinite(s.yaw_rad) &&
               isfinite(s.yaw_rate_rad_s) && isfinite(s.speed_m_s) && isfinite(angle[0]) &&
               isfinite(angle[1]);
    }

    void read_inputs(policy::observation &s, uint64_t now_us)
    {
        motor::feedback feedback;
        motor::get_feedback(feedback);
        for(uint8_t i = 0; i < 2; ++i)
        {
            const auto &wheel = feedback.wheels[i];
            s.iq_a[i] = wheel.iq_a;
            s.request_a[i] = wheel.request_a;
            s.compensation_a[i] = wheel.compensation_a;
        }
        s.bus_v = feedback.bus_v;

        gamepad::state pad{};
        gamepad::get_state(pad);
        if(pad.connected && pad.neutral_seen && fresh(pad.received_us, now_us, gamepad_timeout_us))
        {
            s.forward_m_s = pad.forward * manual_speed_m_s;
            s.turn_rad_s = pad.turn * manual_yaw_rate_rad_s;
        }
    }

    void drive(session &control, const policy::observation &s, float upright_cos, uint64_t now_us)
    {
        const policy::current command = policy::update(s);
        if(control.mode == phase::rising)
        {
            if(!control.rise_us)
            {
                control.rise_us = now_us;
                control.support_rad = s.pitch_rad;
            }
            const uint64_t elapsed = now_us - control.rise_us;
            const float tilt = fabsf(s.pitch_rad);
            if(tilt < .21f && fabsf(s.pitch_rate_rad_s) < 3.5f)
            {
                control.mode = phase::balancing;
            }
            else if(tilt > 1.25f || elapsed > 1100000 ||
                    (elapsed > 450000 && tilt > fabsf(control.support_rad) - .10f))
            {
                standby(control);
                return;
            }
        }
        // 支撑侧初始倾角可以大于平衡退出角。起立越过直立后才按反侧倾倒处理。
        if(upright_cos < cosf(.82f) &&
           (control.mode == phase::balancing || s.pitch_rad * control.support_rad < 0))
        {
            standby(control);
            return;
        }
        if(publish(control, command))
        {
            control.held = command;
            control.last_control_us = now_us;
        }
    }

    void step(session &control)
    {
        sensor::package data{};
        float direction[2];
        const bool sensor_ok = sensor::get_package(data);
        const bool motor_ok = motor::get_directions(direction);
        const uint64_t now_us = esp_timer_get_time();
        const action request = __atomic_exchange_n(&requested_action, action::none, __ATOMIC_ACQ_REL);
        if(request == action::stop)
        {
            standby(control);
        }
        if(control.mode == phase::fault)
        {
            return;
        }
        if(!sensor_ok || !motor_ok)
        {
            if(control.mode == phase::balancing)
            {
                shutdown(control);
            }
            else if(control.mode == phase::rising)
            {
                standby(control);
            }
            return;
        }

        const bool start = request == action::start_from_support &&
                           (control.mode == phase::waiting || control.mode == phase::standby);
        if(control.mode == phase::waiting || start)
        {
            if(control.mode == phase::waiting)
            {
                ESP_LOGI("balance", "Motors aligned, ready");
            }
            sensor::reset_attitude();
            control.previous_imu_us = 0;
            control.mode = start ? phase::rising : phase::standby;
            if(start)
            {
                control.rise_us = 0;
                policy::reset();
            }
        }
        const auto stamp = data.imu.timestamp_us;
        const uint64_t dt_us = !control.previous_imu_us          ? sensor::imu_period_us
                               : stamp > control.previous_imu_us ? stamp - control.previous_imu_us
                                                                 : 0;
        const bool imu_fresh = fresh(stamp, now_us, imu_timeout_us);
        const bool valid = imu_fresh &&
                           fresh(data.left_encoder.timestamp_us, now_us, sensor::encoder_timeout_us) &&
                           fresh(data.right_encoder.timestamp_us, now_us, sensor::encoder_timeout_us);
        if(!dt_us || !valid || dt_us > motor::command_timeout_us)
        {
            // 仅平衡中的短暂迟到可以保持命令，不推进估计器和策略历史。
            if(control.mode == phase::balancing && dt_us <= motor::command_timeout_us && imu_fresh &&
               fresh(control.last_control_us, now_us, motor::command_timeout_us))
            {
                publish(control, control.held);
            }
            else
            {
                standby(control);
                if(dt_us > motor::command_timeout_us)
                {
                    sensor::reset_attitude();
                    control.previous_imu_us = 0;
                }
            }
            return;
        }
        control.previous_imu_us = stamp;
        const float wheels[] = {direction[0] * data.left_encoder.angle_rad,
                                direction[1] * data.right_encoder.angle_rad};
        policy::observation input{};
        // 捕获平衡的这拍仍按起立更新姿态。从下一有效拍开始使用轮地航向约束。
        if(!sensor::update_attitude(data.imu, wheels, control.mode == phase::balancing) ||
           !observe(data, direction, wheels, input))
        {
            standby(control);
            return;
        }
        if(control.mode == phase::standby)
        {
            if(control.command_started && request != action::stop)
            {
                publish(control, {});
            }
            return;
        }
        read_inputs(input, now_us);
        drive(control, input, cosf(data.imu.angle[0]) * cosf(data.imu.angle[1]), now_us);
    }

    void control_task(void *)
    {
        session control{};
        while(true)
        {
            sensor::wait_for_imu();
            step(control);
        }
    }
} // namespace

namespace balance
{
    /** @brief 在 Core 0 创建按 IMU 唤醒的 200 Hz 控制任务，标定后待机。 */
    bool init()
    {
        return xTaskCreatePinnedToCore(control_task, "balance_control", 8192, nullptr, 4, nullptr, 0) ==
               pdPASS;
    }

    /** @brief 提交起立请求，控制任务在标定就绪且待机时接受。 */
    void start()
    {
        __atomic_store_n(&requested_action, action::start_from_support, __ATOMIC_RELEASE);
    }

    /** @brief 下一控制拍退出驱动并续发零电流，保留标定。 */
    void stop()
    {
        __atomic_store_n(&requested_action, action::stop, __ATOMIC_RELEASE);
    }
} // namespace balance
