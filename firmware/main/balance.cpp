#include "balance.h"

#include "motor.h"
#include "gamepad.h"

#include "sensor.h"
#include "attitude.h"
#include "board.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

namespace balance
{
    namespace
    {
        struct observation
        {
            float speed_m_s = 0.0f;
            float pitch_rad = 0.0f;
            float pitch_rate_rad_s = 0.0f;
            float yaw_rad = 0.0f;
            float yaw_rate_rad_s = 0.0f;
            float wheel_position_m = 0.0f;
        };

        struct reference
        {
            float position_m = 0.0f;
            float speed_m_s = 0.0f;
            float yaw_rad = 0.0f;
            float yaw_rate_rad_s = 0.0f;
        };

        struct state
        {
            float distance_m = 0.0f;
            float position_origin_m = 0.0f;

            float position_integral = 0.0f; // integral(reference - measured), m*s
            float yaw_integral = 0.0f;
            float speed_reference_m_s = 0.0f;

            bool first_sample = true;
        };

        struct output
        {
            float current_a[2] = {};
        };

        // 状态依次为位置、速度、俯仰角、俯仰角速度、位置积分；偏航角、偏航角速度、航向积分。
        namespace gains
        {
            constexpr float common[5] = {-17.1618932f, -11.2947138f, -19.6010846f, -1.56821531f, 6.20254694f};
            constexpr float differential[3] = {11.5096077f, 2.08049614f, -1.26071747f};
            constexpr float pitch_trim_rad = -0.001564208089f;
            constexpr float speed_reference_tau_s = 0.075f;
            constexpr float speed_reference_lead_s = 0.2f;
            constexpr float reference_accel_limit_m_s2 = 0.4f;
        } // namespace gains
        constexpr float arm_pitch_rad = 0.1745329252f;
        constexpr float arm_speed_m_s = 0.10f;
        constexpr float max_tilt_rad = 1.5009831567f; // 86°，允许松杆制动时的大倾角。

        constexpr uint64_t imu_timeout_us = 20000;
        constexpr uint64_t encoder_timeout_us = 1500;
        constexpr uint64_t control_timeout_us = 20000;

        constexpr uint32_t arm_samples = 40;

        enum class action : uint32_t
        {
            none,
            start_from_support,
            stop
        };

        action requested_action = action::none;
        /**
         * @brief 将输入限制在对称范围内
         *
         * @param[in] value 待限制的数值
         * @param[in] limit 正数限幅值
         *
         * @return 限幅后的数值
         */
        float clamp(float value, float limit)
        {
            return fmaxf(-limit, fminf(limit, value));
        }

        /**
         * @brief 将传感器姿态和轮速转换为平衡控制观测量
         *
         * @param[in] angle_rad 原坐标系 X、Y、Z 欧拉角，坐标轴向右、向前、向上，单位 rad
         * @param[in] gyro_rad_s 原坐标系机体角速度，单位 rad/s
         * @param[in] wheel_speed_rad_s 左右轮相对车身的转速，前进为正，单位 rad/s
         *
         * @return 前、左、上坐标系下的速度、俯仰角及偏航状态
         */
        observation observe(const float angle_rad[3], const float gyro_rad_s[3],
                            const float wheel_speed_rad_s[2])
        {
            const float sx = sinf(angle_rad[0]);
            const float cx = cosf(angle_rad[0]);
            const float sy = sinf(angle_rad[1]);
            const float cy = cosf(angle_rad[1]);

            const float roll = atan2f(sy, cy * cx);
            const float yaw_offset = atan2f(-sy * sx, cx);
            const float yaw = angle_rad[2] + yaw_offset;

            const float sr = sinf(roll);
            const float cr = cosf(roll);

            observation measured{};
            measured.pitch_rad = atan2f(-cy * sx, hypotf(cx, sy * sx));
            measured.pitch_rate_rad_s = -cr * gyro_rad_s[0] - sr * gyro_rad_s[2];
            measured.yaw_rad = atan2f(sinf(yaw), cosf(yaw));
            measured.yaw_rate_rad_s =
                (-sr * gyro_rad_s[0] + cr * gyro_rad_s[2]) / fmaxf(0.2f, cosf(measured.pitch_rad));
            measured.speed_m_s = board::wheel_radius_m * cosf(yaw_offset) *
                                 ((wheel_speed_rad_s[0] + wheel_speed_rad_s[1]) * 0.5f - gyro_rad_s[0]);

            return measured;
        }

        // 先算双轮电流之和与右减左差值，优先为平衡分配电流。
        output update(const observation& measured, const reference& target, float speed_limit,
                      state& controller, float dt_s)
        {
            if(controller.first_sample)
            {
                controller.position_origin_m = measured.wheel_position_m;
                controller.first_sample = false;
            }
            controller.distance_m = measured.wheel_position_m - controller.position_origin_m;
            output out{};
            // 一阶速度参考仅作用于目标，实测反馈不增加滤波延迟。
            const float requested_speed = clamp(target.speed_m_s, speed_limit);
            const float reference_rate =
                (requested_speed - controller.speed_reference_m_s) / (gains::speed_reference_tau_s + dt_s);
            controller.speed_reference_m_s += dt_s * reference_rate;
            // 只对参考的变化率做有界超前补偿。
            const float target_speed_m_s = clamp(
                controller.speed_reference_m_s +
                    gains::speed_reference_lead_s * clamp(reference_rate, gains::reference_accel_limit_m_s2),
                speed_limit);

            const float position_error = controller.distance_m - target.position_m;
            const float yaw_delta = measured.yaw_rad - target.yaw_rad;
            const float yaw_error = atan2f(sinf(yaw_delta), cosf(yaw_delta));
            const float common = -(gains::common[0] * position_error +
                                   gains::common[1] * (measured.speed_m_s - target_speed_m_s) +
                                   gains::common[2] * (measured.pitch_rad - gains::pitch_trim_rad) +
                                   gains::common[3] * measured.pitch_rate_rad_s +
                                   gains::common[4] * controller.position_integral);
            const float differential =
                -(gains::differential[0] * yaw_error +
                  gains::differential[1] * (measured.yaw_rate_rad_s - target.yaw_rate_rad_s) +
                  gains::differential[2] * controller.yaw_integral);

            // 转向仅使用分配平衡电流后的剩余裕量。
            constexpr float current_limit = 4.0f;
            const float balance_current = clamp(0.5f * common, current_limit);
            const float yaw_limit = fmaxf(0.0f, current_limit - fabsf(balance_current));
            const float yaw_current = clamp(0.5f * differential, yaw_limit);
            const bool balance_saturated = fabsf(0.5f * common) > current_limit;
            const bool yaw_saturated = fabsf(0.5f * differential) > yaw_limit;

            out.current_a[0] = balance_current - yaw_current;
            out.current_a[1] = balance_current + yaw_current;

            // 输出后再前向 Euler 积分，饱和时仅允许向退出饱和方向累加。
            const float position_increment = -dt_s * position_error;
            const float yaw_increment = -dt_s * yaw_error;
            if(!balance_saturated || common * (-gains::common[4] * position_increment) <= 0.0f)
            {
                controller.position_integral = clamp(controller.position_integral + position_increment, 0.3f);
            }
            if(!yaw_saturated || differential * (-gains::differential[2] * yaw_increment) <= 0.0f)
            {
                controller.yaw_integral = clamp(controller.yaw_integral + yaw_increment, 0.5f);
            }
            return out;
        }

        void advance_manual_reference(reference& target, bool& braking, float& brake_speed,
                                      const observation& measured, float distance, float speed, float turn,
                                      float dt_s)
        {
            if(speed != 0.0f)
            {
                target.position_m += speed * dt_s;
                braking = true;
                brake_speed = measured.speed_m_s;
            }
            else if(braking)
            {
                target.position_m = distance;
                if(fabsf(measured.speed_m_s) < 0.03f || measured.speed_m_s * brake_speed <= 0.0f)
                {
                    braking = false;
                }
            }
            const float heading = target.yaw_rad + turn * dt_s;
            target.yaw_rad = heading - 6.28318530718f * floorf((heading + 3.14159265359f) / 6.28318530718f);
            target.speed_m_s = speed;
            target.yaw_rate_rad_s = turn;
        }

        /**
         * @brief 检查微秒时间戳是否有效且未超时
         *
         * @param[in] timestamp_us 采样时间戳
         * @param[in] now_us 当前时间
         * @param[in] timeout_us 最大允许延迟
         *
         * @return true 数据有效且未超时
         * @return false 时间戳无效或数据已超时
         */
        bool fresh(uint64_t timestamp_us, uint64_t now_us, uint64_t timeout_us)
        {
            return timestamp_us != 0 && now_us >= timestamp_us && now_us - timestamp_us <= timeout_us;
        }
    } // namespace

    namespace
    {
        constexpr uint64_t gamepad_timeout_us = 300000;
        constexpr float manual_speed_m_s = 0.9f;
        constexpr float manual_yaw_rate_rad_s = 3.1415926536f;

        struct session
        {
            state controller{};
            reference target{};
            float speed_limit = 0.35f; // 起立接管后、摇杆参考接手前的速度参考上限，m/s
            output held_command{};

            uint64_t previous_imu_us = 0;
            uint64_t last_control_us = 0;
            uint32_t arm_samples = 0;
            uint64_t recovery_start_us = 0;
            float recovery_start_pitch = 0.0f;

            bool previous_ready = false;
            bool output_enabled = false;
            bool active = false;
            bool stopped = false;
            bool command_started = false;
            bool manual_control = false;
            bool manual_braking = false;
            bool recovering = false;
            bool capture_braking = false;
            float brake_speed_m_s = 0.0f;
        };

        /**
         * @brief 将车体正方向电流转换为两台电机的目标电流
         *
         * @param[in, out] control 当前运行状态
         * @param[in] command 车体正方向电流
         *
         * @return true 两台电机均接收命令
         * @return false 命令失败，已锁存停机
         */
        bool send_current(session& control, const output& command)
        {
            const bool accepted = motor::set_iq(command.current_a[0], command.current_a[1]);

            if(accepted)
            {
                control.command_started = true;
            }
            else
            {
                motor::emergency_stop();
                control.active = false;
                control.stopped = true;
            }

            return accepted;
        }

        /**
         * @brief 清除控制历史和遥控停车状态，不改变硬件故障
         *
         * @note 保留命令下发状态，软退出后仍需续发零电流
         */
        void reset_control(session& control)
        {
            control.active = false;
            control.recovering = false;
            control.capture_braking = false;
            control.recovery_start_us = 0;

            control.arm_samples = 0;
            control.manual_control = false;
            control.manual_braking = false;
            control.brake_speed_m_s = 0.0f;
            control.held_command = output{};
            control.last_control_us = 0;
            control.controller = state{};
            control.target = reference{};
        }

        /**
         * @brief 软退出平衡，保留电机校准并等待扶正
         */
        void standby(session& control)
        {
            reset_control(control);

            if((control.output_enabled || control.command_started) && !control.stopped)
            {
                send_current(control, output{});
            }
        }

        // 接管时清空积分并以当前航向为目标，制动阶段跟随实际轮程。
        void begin_balance(session& control, const observation& measured)
        {
            control.active = true;
            control.capture_braking = control.recovering && fabsf(measured.speed_m_s) > 0.03f;
            control.brake_speed_m_s = measured.speed_m_s;
            control.recovering = false;
            control.controller = state{};
            control.target = reference{};
            control.target.yaw_rad = measured.yaw_rad;
            // 接管时从当前轮速开始，沿用 LQI 的速度参考动态回到零速。
            if(control.capture_braking)
            {
                control.controller.speed_reference_m_s = measured.speed_m_s;
            }
        }

        // 倾角退出后只有重新满足直立、静止和回中条件才接管；LB 会撤销使能。
        bool arm(session& control, const observation& measured, const gamepad::state& pad, float upright_cos,
                 uint64_t now_us)
        {
            if(!send_current(control, output{}))
            {
                return false;
            }

            const bool centered = !pad.connected || (fresh(pad.received_us, now_us, gamepad_timeout_us) &&
                                                     pad.forward == 0.0f && pad.turn == 0.0f);

            if(upright_cos >= cosf(arm_pitch_rad) && fabsf(measured.speed_m_s) <= arm_speed_m_s &&
               fabsf(measured.pitch_rate_rad_s) <= 0.35f && centered)
            {
                ++control.arm_samples;
            }
            else
            {
                control.arm_samples = 0;
            }

            if(control.arm_samples < arm_samples)
            {
                return false;
            }

            begin_balance(control, measured);
            return true;
        }

        void lift_from_support(session& control, const observation& measured, uint64_t now_us)
        {
            constexpr float max_support_pitch = 1.25f;
            constexpr float capture_pitch = 0.21f;
            constexpr float max_lift_current_a = 3.55f;
            const float tilt = fabsf(measured.pitch_rad);
            if(!control.recovery_start_us)
            {
                control.recovery_start_us = now_us;
                control.recovery_start_pitch = tilt;
            }

            const uint64_t elapsed = now_us - control.recovery_start_us;
            if(tilt < capture_pitch && fabsf(measured.pitch_rate_rad_s) < 3.5f)
            {
                begin_balance(control, measured);
                return;
            }

            if(tilt > max_support_pitch || elapsed > 1100000 ||
               (elapsed > 450000 && tilt > control.recovery_start_pitch - 0.10f))
            {
                standby(control);
                control.output_enabled = false;
                return;
            }

            const float ramp = fminf(1.0f, elapsed * (1.0f / 45000.0f));
            const float current = clamp(10.0f * measured.pitch_rad + 1.05f * measured.pitch_rate_rad_s,
                                        ramp * max_lift_current_a);
            const float steering =
                clamp(-0.5f * measured.yaw_rate_rad_s, fminf(0.8f, max_lift_current_a - fabsf(current)));
            output command{};
            command.current_a[0] = current - steering;
            command.current_a[1] = current + steering;
            if(send_current(control, command))
            {
                control.held_command = command;
                control.last_control_us = now_us;
            }
        }

        /**
         * @brief 将手柄输入转换为速度、偏航角速度和停车位置
         *
         * @note 松杆制动到首次零速附近即锁定停车点，掉线按松杆处理
         */
        void update_reference(session& control, const observation& measured, const gamepad::state& pad,
                              uint64_t now_us, float dt_s)
        {
            const float distance_m = control.controller.first_sample
                                         ? 0.0f
                                         : measured.wheel_position_m - control.controller.position_origin_m;
            if(control.capture_braking)
            {
                control.target.position_m = distance_m;
                if(fabsf(measured.speed_m_s) < 0.03f || measured.speed_m_s * control.brake_speed_m_s <= 0.0f)
                {
                    control.capture_braking = false;
                }
                return;
            }

            if(!pad.neutral_seen && !control.manual_control)
            {
                return;
            }

            if(!control.manual_control)
            {
                control.target.position_m = control.controller.distance_m;
                control.target.speed_m_s = 0.0f;
                control.target.yaw_rate_rad_s = 0.0f;
                control.target.yaw_rad = measured.yaw_rad;
            }

            control.manual_control = true;
            control.speed_limit = manual_speed_m_s;

            const bool input_fresh =
                pad.connected && pad.neutral_seen && fresh(pad.received_us, now_us, gamepad_timeout_us);
            const float speed = input_fresh ? manual_speed_m_s * pad.forward : 0.0f;
            const float turn = input_fresh ? manual_yaw_rate_rad_s * pad.turn : 0.0f;

            advance_manual_reference(control.target, control.manual_braking, control.brake_speed_m_s,
                                     measured, distance_m, speed, turn, dt_s);
        }

        /**
         * @brief 在 Core 0 按 IMU 更新执行姿态估计和平衡控制
         *
         * @note 通知只用于唤醒，数据新鲜度和积分间隔均由采样时间戳决定
         */
        void control_task(void*)
        {
            session control{};

            while(true)
            {
                sensor::wait_for_imu();

                sensor::package sensors{};
                float direction[2];
                const bool sensor_ok = sensor::get_package(sensors);
                const bool motor_ok = motor::get_directions(direction);
                const uint64_t now_us = static_cast<uint64_t>(esp_timer_get_time());
                const action request = __atomic_exchange_n(&requested_action, action::none, __ATOMIC_ACQ_REL);

                if(request == action::stop)
                {
                    standby(control);
                    control.output_enabled = false;
                }

                if(!sensor_ok || !motor_ok)
                {
                    if(control.active)
                    {
                        motor::emergency_stop();
                        control.stopped = true;
                    }

                    control.previous_ready = false;
                    reset_control(control);
                    continue;
                }

                const bool start_requested =
                    request == action::start_from_support && !control.active && !control.recovering;
                if(!control.previous_ready || start_requested)
                {
                    if(!control.previous_ready)
                    {
                        ESP_LOGI("balance", "Motors aligned, ready");
                    }
                    attitude::reset();
                    reset_control(control);
                    control.previous_imu_us = 0;
                    control.previous_ready = true;

                    if(start_requested)
                    {
                        control.output_enabled = true;
                        control.recovering = true;
                    }
                }

                const bool fresh_data =
                    fresh(sensors.imu.timestamp_us, now_us, imu_timeout_us) &&
                    fresh(sensors.left_encoder.timestamp_us, now_us, encoder_timeout_us) &&
                    fresh(sensors.right_encoder.timestamp_us, now_us, encoder_timeout_us);
                const uint64_t dt_us = control.previous_imu_us == 0 ? 5000
                                       : sensors.imu.timestamp_us > control.previous_imu_us
                                           ? sensors.imu.timestamp_us - control.previous_imu_us
                                           : 0;

                if(dt_us == 0 || !fresh_data || dt_us > control_timeout_us)
                {
                    if(control.active && dt_us <= control_timeout_us &&
                       fresh(control.last_control_us, now_us, control_timeout_us) &&
                       fresh(sensors.imu.timestamp_us, now_us, imu_timeout_us))
                    {
                        // 短时迟到保持上一有效电流，不清除积分和停车位置。
                        send_current(control, control.held_command);
                    }
                    else
                    {
                        standby(control);

                        if(dt_us > control_timeout_us)
                        {
                            attitude::reset();
                            control.previous_imu_us = 0;
                        }
                    }

                    continue;
                }

                control.previous_imu_us = sensors.imu.timestamp_us;

                const float wheel_angle_rad[2] = {direction[0] * sensors.left_encoder.angle_rad,
                                                  direction[1] * sensors.right_encoder.angle_rad};

                if(!attitude::update(sensors.imu, wheel_angle_rad, control.active))
                {
                    standby(control);
                    continue;
                }

                const float wheel_speed_rad_s[2] = {direction[0] * sensors.left_encoder.speed_rad_s,
                                                    direction[1] * sensors.right_encoder.speed_rad_s};
                observation measured = observe(sensors.imu.angle, sensors.imu.gyro, wheel_speed_rad_s);
                measured.wheel_position_m =
                    board::wheel_radius_m *
                    (0.5f * (wheel_angle_rad[0] + wheel_angle_rad[1]) + measured.pitch_rad);
                const bool valid = isfinite(measured.pitch_rad) && isfinite(measured.pitch_rate_rad_s) &&
                                   isfinite(measured.yaw_rad) && isfinite(measured.yaw_rate_rad_s) &&
                                   isfinite(measured.speed_m_s) && isfinite(sensors.imu.angle[0]) &&
                                   isfinite(sensors.imu.angle[1]);

                if(!valid)
                {
                    standby(control);
                    continue;
                }

                const float dt_s = static_cast<float>(dt_us) * 1.0e-6f;
                const float upright_cos = cosf(sensors.imu.angle[0]) * cosf(sensors.imu.angle[1]);

                if(control.recovering && !control.stopped)
                {
                    lift_from_support(control, measured, now_us);
                }
                if(!control.recovering && upright_cos < cosf(max_tilt_rad))
                {
                    standby(control);
                }
                else if(!control.recovering && !control.output_enabled)
                {
                    // 首次下发后保持零电流续发，正常停止不触发电机命令看门狗。
                    if(control.command_started && !control.stopped)
                    {
                        send_current(control, output{});
                    }
                }
                else if(!control.recovering && !control.stopped)
                {
                    gamepad::state pad{};
                    gamepad::get_state(pad);

                    if(control.active || arm(control, measured, pad, upright_cos, now_us))
                    {
                        update_reference(control, measured, pad, now_us, dt_s);

                        const output command =
                            update(measured, control.target, control.speed_limit, control.controller, dt_s);

                        if(!isfinite(command.current_a[0]) || !isfinite(command.current_a[1]))
                        {
                            motor::emergency_stop();
                            control.active = false;
                            control.stopped = true;
                        }
                        else if(send_current(control, command))
                        {
                            control.held_command = command;
                            control.last_control_us = now_us;
                        }
                    }
                }
            }
        }
    } // namespace

    /**
     * @brief 在 Core 0 创建平衡任务，按 IMU 时间戳以 200 Hz 更新，初始待机。
     * @return 任务创建成功时返回 true。
     */
    bool init()
    {
        return xTaskCreatePinnedToCore(control_task, "balance_control", 8192, nullptr, 4, nullptr, 0) ==
               pdPASS;
    }

    /**
     * @brief 请求从支撑板起立；控制任务仅在电机就绪且未起立、未平衡时接受。
     */
    void start()
    {
        __atomic_store_n(&requested_action, action::start_from_support, __ATOMIC_RELEASE);
    }

    /**
     * @brief 请求下一控制周期撤销电流并退出平衡，保留标定结果。
     */
    void stop()
    {
        __atomic_store_n(&requested_action, action::stop, __ATOMIC_RELEASE);
    }
} // namespace balance
