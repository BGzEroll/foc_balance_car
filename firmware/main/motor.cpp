#include "motor.h"
#include "dob.h"

#include "sensor.h"
#include <math.h>
#include "driver/gpio.h"
#include "esp_intr_alloc.h"
#include "soc/interrupts.h"
#include "driver/mcpwm_prelude.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_attr.h"
#include "esp_cpu.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#include "hal/adc_ll.h"
#include "hal/mcpwm_ll.h"
#pragma GCC diagnostic pop
#include "soc/mcpwm_struct.h"
#include "soc/sens_reg.h"

#include "board.h"

namespace motor
{
    namespace
    {
        enum class fault_code : uint32_t
        {
            none = 0,
            sensor_init,
            sensor_timeout,
            bus_voltage,
            bus_stale,
            adc_read,
            overcurrent,
            sample_timeout,
            pwm_update,
            alignment,
            task_timeout,
            command_timeout,
            emergency_stop
        };

        namespace adc
        {
            constexpr uint32_t cpu_mhz = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
            constexpr uint32_t baseline_count = 512;
            adc_oneshot_unit_handle_t handle = nullptr;
            uint16_t voltage_mv[4096] = {};
            float offset_v[4] = {};
            uint16_t bus_low = 0;
            uint16_t bus_high = 4095;

            bool read(adc_channel_t channel, uint16_t& raw);

            /**
             * @brief 初始化 ADC1、校准查找表和四路零电流偏置
             *
             * @note 初始化时电机 PWM 必须保持关闭
             */
            void init()
            {
                adc_oneshot_unit_init_cfg_t unit{};
                unit.unit_id = ADC_UNIT_1;
                ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit, &handle));

                adc_oneshot_chan_cfg_t config{};
                config.atten = ADC_ATTEN_DB_12;
                config.bitwidth = ADC_BITWIDTH_12;

                for(uint32_t ch = 0; ch < 5; ++ch)
                {
                    ESP_ERROR_CHECK(adc_oneshot_config_channel(handle, board::adc_channels[ch], &config));
                }

                // ESP32-S3 的 ADC1 通道在相同衰减和位宽下共用电压校准表
                adc_cali_curve_fitting_config_t cal_config{};
                cal_config.unit_id = ADC_UNIT_1;
                cal_config.chan = board::adc_channels[0];
                cal_config.atten = ADC_ATTEN_DB_12;
                cal_config.bitwidth = ADC_BITWIDTH_12;

                adc_cali_handle_t calibration = nullptr;
                ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cal_config, &calibration));

                for(uint32_t raw = 0; raw < 4096; ++raw)
                {
                    int mv = 0;
                    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(calibration, raw, &mv));
                    voltage_mv[raw] = static_cast<uint16_t>(mv < 0 ? 0 : mv);
                }

                ESP_ERROR_CHECK(adc_cali_delete_scheme_curve_fitting(calibration));

                // 先通过驱动配置各通道衰减，再切换到与运行时一致的 RTC ADC1 时序。
                for(auto ch : board::adc_channels)
                {
                    int raw;
                    ESP_ERROR_CHECK(adc_oneshot_read(handle, ch, &raw));
                }
                // S3 RTC ADC1 连续供电。三个放大器等待字段从 10 改为 1。
                // SAR 分频字段 0 配合 sample cycle 2，固定采用两次连续转换。
                adc_ll_set_sar_clk_div(ADC_UNIT_1, 0);
                SENS.sar_amp_ctrl1.val = 0x10001;
                SENS.sar_amp_ctrl2.sar_amp_wait3 = 1;
                adc_ll_set_sample_cycle(2);
                for(uint32_t n = 0; n < baseline_count; ++n)
                {
                    for(uint32_t ch = 0; ch < 4; ++ch)
                    {
                        uint16_t raw;
                        ESP_ERROR_CHECK(read(board::adc_channels[ch], raw) ? ESP_OK : ESP_ERR_TIMEOUT);
                        offset_v[ch] += voltage_mv[raw] * (0.001f / baseline_count);
                    }
                }

                for(uint32_t raw = 0; raw < 4096; ++raw)
                {
                    const float voltage = voltage_mv[raw] * 0.003f;

                    if(voltage < 5.0f)
                    {
                        bus_low = raw;
                    }

                    if(voltage <= 13.0f)
                    {
                        bus_high = raw;
                    }
                }
            }

            /**
             * @brief 在 MCPWM ISR 内采集一个 ADC1 通道
             *
             * @param[in] channel ADC 通道
             * @param[out] raw 原始 ADC 值
             *
             * @return true 转换完成
             * @return false ADC 忙或转换超时
             */
            inline bool begin(adc_channel_t channel)
            {
                const uint32_t idle = esp_cpu_get_cycle_count();

                while(SENS.sar_slave_addr1.meas_status != 0)
                {
                    if(esp_cpu_get_cycle_count() - idle >= cpu_mhz * 20 &&
                       SENS.sar_slave_addr1.meas_status != 0)
                    {
                        return false;
                    }
                }

                // 写 0 再写 1 启动，省去 LL 内部的重复等待及三次寄存器读改写。
                const uint32_t select =
                    SENS_MEAS1_START_FORCE | SENS_SAR1_EN_PAD_FORCE | (1U << (SENS_SAR1_EN_PAD_S + channel));
                SENS.sar_meas1_ctrl2.val = select;
                SENS.sar_meas1_ctrl2.val = select | SENS_MEAS1_START_SAR;
                return true;
            }

            inline bool finish(uint16_t& raw, uint32_t start)
            {
                for(;;)
                {
                    const uint32_t result = SENS.sar_meas1_ctrl2.val;
                    if(result & SENS_MEAS1_DONE_SAR)
                    {
                        raw = result & SENS_MEAS1_DATA_SAR_M;
                        return true;
                    }
                    if(esp_cpu_get_cycle_count() - start >= cpu_mhz * 20 &&
                       !SENS.sar_meas1_ctrl2.meas1_done_sar)
                    {
                        return false;
                    }
                }
            }

            bool IRAM_ATTR read(adc_channel_t channel, uint16_t& raw)
            {
                return begin(channel) && finish(raw, esp_cpu_get_cycle_count());
            }

            /**
             * @brief 判断母线采样是否在 5–13 V 范围内
             *
             * @param[in] raw ADC 原始值
             *
             * @return true 在范围内
             */
            bool IRAM_ATTR valid_bus(uint16_t raw)
            {
                return raw >= bus_low && raw <= bus_high;
            }

            /**
             * @brief 转换一相电流
             *
             * @param[in] channel 电流 ADC 通道索引 0–3
             * @param[in] raw ADC 原始值
             *
             * @return 测量电流，单位 A
             */
            float current(uint32_t channel, uint16_t raw)
            {
                constexpr float gain = -4.0f;
                return (voltage_mv[raw] * 0.001f - offset_v[channel]) * gain;
            }

            /**
             * @brief 转换母线电压
             *
             * @param[in] raw ADC 原始值
             *
             * @return 母线电压，单位 V
             */
            float voltage(uint16_t raw)
            {
                return voltage_mv[raw] * 0.003f;
            }
        } // namespace adc

        namespace pwm
        {
            // 主计数器 80 MHz，中心对齐的完整载波周期为 100 µs。
            constexpr uint32_t period = 8000;
            constexpr uint32_t cycles_per_tick = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ / 80;
            constexpr uint32_t peak = period / 2;
            constexpr uint32_t neutral = peak / 2;
            constexpr uint32_t min_duty = 320;
            constexpr uint32_t max_duty = peak - min_duty;
            constexpr uint32_t sample_timer_index = 1;
            constexpr int32_t sample_guard_ticks = 160;
            // 按实测每相约 3.5 us 安排时隙，实际开始及结束仍逐相验窗。
            constexpr int32_t conversion_ticks = 280;
            constexpr int32_t sample_latency_ticks = 160;
            constexpr int32_t earliest_tick = 1600;
            constexpr uint32_t advance_ticks = 3540; // 44.25 us，给最窄相预留中断响应时间
            constexpr uint32_t sample_timeout_us = 1000;
            // 样本间隔上限之外，给 FOC 运算和下一次影子寄存器提交各留一个 PWM 周期。
            constexpr uint32_t pwm_command_timeout_us = sample_timeout_us + 2U * (period / 80U);
            constexpr uint32_t bus_timeout_us = 5000;

            struct sample
            {
                uint32_t timestamp_us = 0;
                uint32_t cycle = 0;
                uint32_t sequence = 0;
                uint16_t raw_a = 0;
                uint16_t raw_b = 0;
                uint16_t raw_bus = 0;
                uint32_t duty_a = neutral;
                uint32_t duty_b = neutral;
                uint32_t a_start = 0;
                uint32_t a_end = 0;
                uint32_t b_start = 0;
                uint32_t b_end = 0;
                bool enabled = false, valid = false;
            };

            struct command
            {
                uint32_t sample_us = 0;
                uint32_t duty_a = neutral;
                uint32_t duty_b = neutral;
                uint32_t duty_c = neutral;
            };

            struct drive_state
            {
                mcpwm_timer_handle_t timer, sample_timer;
                mcpwm_oper_handle_t operators[2];
                mcpwm_gen_handle_t generators[3];
                command queued, applied;
                sample latest;
                uint32_t trigger, planned, cycle, sequence;
            };
            drive_state drive[2]{};
            inline mcpwm_dev_t* unit(uint32_t i)
            {
                return i ? &MCPWM1 : &MCPWM0;
            }
            constexpr uint32_t empty_event = MCPWM_LL_EVENT_TIMER_EMPTY(0);
            constexpr uint32_t sample_event = MCPWM_LL_EVENT_TIMER_FULL(sample_timer_index);
            uint32_t wanted = 0;
            uint32_t enabled = 0;
            uint32_t pending = 0;
            uint32_t mask = 0;

            uint32_t heartbeat_us = 0;
            uint32_t last_valid_sample_us[2] = {};
            uint32_t bus_raw = 0;
            uint32_t bus_us = 0;

            uint32_t fault = 0;
            /**
             * @brief 获取当前 32 位微秒时间
             *
             * @return 当前微秒计数
             */
            uint32_t IRAM_ATTR now32()
            {
                return static_cast<uint32_t>(esp_timer_get_time());
            }

            /**
             * @brief 读取主 PWM 定时器的等效相位
             *
             * @return 周期内相位计数
             */
            uint32_t IRAM_ATTR phase(uint32_t i)
            {
                mcpwm_timer_status_reg_t status{};
                status.val = unit(i)->timer[0].timer_status.val;
                const uint32_t value =
                    status.timer_direction ? period - status.timer_value : status.timer_value;
                return value % period;
            }

            void IRAM_ATTR stop()
            {
                __atomic_store_n(&wanted, 0U, __ATOMIC_RELEASE);
                for(auto& d : drive)
                {
                    for(auto gen : d.generators)
                    {
                        mcpwm_generator_set_force_level(gen, 0, true);
                    }
                }
                __atomic_store_n(&enabled, 0U, __ATOMIC_RELEASE);
                __atomic_store_n(&pending, 0U, __ATOMIC_RELEASE);
            }

            /**
             * @brief 锁存首个故障并立即停机
             */
            void IRAM_ATTR trip(fault_code code)
            {
                uint32_t expected = 0;
                __atomic_compare_exchange_n(&fault, &expected, static_cast<uint32_t>(code), false,
                                            __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
                stop();
            }

            /**
             * @brief 获取当前锁存故障
             *
             * @return 故障代码，none 表示无故障
             */
            fault_code get_fault_code()
            {
                return static_cast<fault_code>(__atomic_load_n(&fault, __ATOMIC_ACQUIRE));
            }

            /**
             * @brief 检查当前是否已经释放 PWM 输出
             *
             * @return true 输出处于运行状态
             */
            bool is_running()
            {
                return __atomic_load_n(&enabled, __ATOMIC_ACQUIRE) == 3;
            }

            /**
             * @brief 检查是否有输出请求
             *
             * @return true 正在启动或运行
             */
            bool is_requested()
            {
                return __atomic_load_n(&wanted, __ATOMIC_ACQUIRE) != 0;
            }

            /**
             * @brief 更新控制任务心跳
             *
             * @param[in] timestamp_us 当前 32 位微秒计数
             */
            void heartbeat(uint32_t timestamp_us)
            {
                __atomic_store_n(&heartbeat_us, timestamp_us, __ATOMIC_RELEASE);
            }

            /**
             * @brief 请求单电机或双电机开始输出
             *
             * @param[in] new_mask bit0 为左电机，bit1 为右电机
             *
             * @return true 接受启动请求
             * @return false 已经运行或存在故障
             */
            bool start(uint32_t new_mask)
            {
                if(new_mask == 0 || new_mask > 3 || is_requested() || is_running() ||
                   get_fault_code() != fault_code::none)
                {
                    return false;
                }

                const uint32_t now = now32();
                __atomic_store_n(&mask, new_mask, __ATOMIC_RELEASE);

                for(uint32_t i = 0; i < 2; ++i)
                {
                    last_valid_sample_us[i] = now;
                }

                __atomic_store_n(&wanted, 1U, __ATOMIC_RELEASE);
                return true;
            }

            /**
             * @brief 获取当前母线 ADC 值与最近成功采样时间
             *
             * @param[out] raw 原始母线 ADC 值
             * @param[out] stamp_us 原始 32 位微秒时间戳
             */
            void get_bus(uint16_t& raw, uint32_t& stamp_us)
            {
                raw = __atomic_load_n(&bus_raw, __ATOMIC_ACQUIRE);
                stamp_us = __atomic_load_n(&bus_us, __ATOMIC_ACQUIRE);
            }

            /**
             * @brief 读取最新电机电流采样快照
             *
             * @param[in] index 电机索引
             * @param[out] out 采样数据
             *
             * @return true 数据一致
             */
            bool get_sample(uint8_t index, uint32_t seen, sample& out)
            {
                const auto& value = drive[index].latest;
                if(__atomic_load_n(&value.sequence, __ATOMIC_ACQUIRE) == seen)
                {
                    return false;
                }
                const auto level = portSET_INTERRUPT_MASK_FROM_ISR();
                out = value;
                portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
                return true;
            }

            // 优先采集低侧窗口较窄的相，给第二相留出足够的下降沿余量。
            inline bool reverse(const command& cmd)
            {
                return cmd.duty_b > cmd.duty_a;
            }

            void IRAM_ATTR write_shadow(uint32_t i, const command& value)
            {
                auto* hw = unit(i);
                auto& d = drive[i];
                const bool swap = reverse(value);
                int32_t a = swap ? value.duty_b : value.duty_a;
                int32_t b = swap ? value.duty_a : value.duty_b;
                int32_t lower = (a > b - conversion_ticks ? a : b - conversion_ticks) + sample_guard_ticks;
                int32_t upper_a = period - a - sample_guard_ticks - conversion_ticks;
                int32_t upper_b = period - b - sample_guard_ticks - 2 * conversion_ticks;
                int32_t upper = (upper_a < upper_b ? upper_a : upper_b) - sample_latency_ticks;
                int32_t trigger = lower <= upper ? lower : (lower + upper) / 2;
                // 限制提前量，避免左右两组的 ADC 时隙相撞，1600 tick = 20 us。

                if(trigger < earliest_tick && upper >= earliest_tick)
                {
                    trigger = earliest_tick;
                }
                // 高调制先发中断，等主计数器进入有效低侧窗口再发起转换。
                if(trigger > int32_t(advance_ticks))
                {
                    trigger = advance_ticks;
                }
                // S3 的 GEN_TSTMP 仅低 16 位有效。整字写避免三次 APB 读改写。
                hw->operators[0].timestamp[0].val = value.duty_a;
                hw->operators[0].timestamp[1].val = value.duty_b;
                hw->operators[1].timestamp[0].val = value.duty_c;
                mcpwm_ll_timer_set_sync_phase_value(hw, sample_timer_index, peak - trigger);
                d.trigger = trigger;
                d.queued = value;
            }

            // 同核直接写下一 TEZ 的影子寄存器，三相与下一周期采样计划一起发布。
            void set_command(uint8_t index, const command& value)
            {
                // 离 TEZ 不足 5 us 时，等待锁存后再整组写入，不丢掉迟到命令。
                for(;;)
                {
                    const auto level = portSET_INTERRUPT_MASK_FROM_ISR();
                    const auto begin = phase(index);
                    if(begin >= 7600 || (mcpwm_ll_intr_get_status(unit(index)) & empty_event))
                    {
                        portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
                        while(phase(index) >= 7600)
                        {
                        }
                        continue;
                    }
                    write_shadow(index, value);
                    const auto end = phase(index);
                    portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
                    if(end < begin || end > 7840)
                    {
                        trip(fault_code::pwm_update);
                    }
                    return;
                }
            }

            void IRAM_ATTR on_empty(uint8_t index)
            {
                auto& d = drive[index];
                // TEZ 时影子比较值已生效，本周期验窗必须配对同一份占空比。
                const uint32_t now = now32();
                ++d.cycle;
                d.applied = d.queued;
                d.planned = d.trigger;
                const uint32_t bit = 1U << index;
                if(wanted && !(enabled & bit))
                {
                    if(pending & bit)
                    {
                        __atomic_fetch_or(&enabled, bit, __ATOMIC_RELEASE);
                    }
                    else
                    {
                        // 下一零点同时装入中性比较值和强制释放，标定时另一组仍拉低。
                        write_shadow(index, command{});
                        for(uint32_t op = 0; op < 2; ++op)
                        {
                            auto& reg = unit(index)->operators[op].gen_force;
                            mcpwm_gen_force_reg_t force{};
                            force.val = reg.val;
                            force.gen_cntuforce_upmethod = 1;
                            force.gen_a_cntuforce_mode = force.gen_b_cntuforce_mode = (mask & bit) ? 0 : 1;
                            reg.val = force.val;
                        }
                        pending |= bit;
                    }
                }
                if(enabled == 3 && (mask & bit) && d.applied.sample_us &&
                   now - d.applied.sample_us > pwm_command_timeout_us)
                {
                    trip(fault_code::sample_timeout);
                }
                if(index)
                {
                    return;
                }
                if(wanted)
                {
                    if(static_cast<int32_t>(now - __atomic_load_n(&heartbeat_us, __ATOMIC_ACQUIRE)) > 3000)
                    {
                        trip(fault_code::task_timeout);
                    }
                    else if(now - __atomic_load_n(&bus_us, __ATOMIC_ACQUIRE) > bus_timeout_us)
                    {
                        trip(fault_code::bus_stale);
                    }
                    else if(enabled)
                    {
                        const uint32_t active = __atomic_load_n(&mask, __ATOMIC_ACQUIRE);

                        for(uint32_t i = 0; i < 2; ++i)
                        {
                            if((active & (1U << i)) && now - last_valid_sample_us[i] > sample_timeout_us)
                            {
                                trip(fault_code::sample_timeout);
                                break;
                            }
                        }
                    }
                }

                static uint32_t divider = 0;

                if(++divider >= 10)
                {
                    divider = 0;
                    uint16_t raw = 0;

                    if(adc::read(board::bus_channel, raw))
                    {
                        __atomic_store_n(&bus_raw, raw, __ATOMIC_RELEASE);
                        __atomic_store_n(&bus_us, now32(), __ATOMIC_RELEASE);

                        if(enabled && !adc::valid_bus(raw))
                        {
                            trip(fault_code::bus_voltage);
                        }
                    }
                    else if(enabled)
                    {
                        trip(fault_code::adc_read);
                    }
                }
            }

            void IRAM_ATTR on_sample(uint8_t index)
            {
                auto& d = drive[index];
                auto& out = d.latest;
                const bool swap = reverse(d.applied);
                if(d.planned == advance_ticks)
                {
                    const uint32_t first = swap ? d.applied.duty_b : d.applied.duty_a;
                    uint32_t tick = phase(index);
                    while(tick >= advance_ticks && tick < first + sample_guard_ticks)
                    {
                        tick = phase(index);
                    }
                }
                out.timestamp_us = now32();
                out.a_start = phase(index);
                const uint32_t cycles = esp_cpu_get_cycle_count();
                const bool started = adc::begin(board::adc_channels[index * 2 + swap]);
                const uint32_t first_start = esp_cpu_get_cycle_count();
                // SAR 转换期间整理本周期占空比及母线快照，不插入可能抢占的工作。
                out.cycle = d.cycle;
                out.duty_a = d.applied.duty_a;
                out.duty_b = d.applied.duty_b;
                out.raw_bus = __atomic_load_n(&bus_raw, __ATOMIC_ACQUIRE);
                uint16_t a = 0, b = 0;
                const bool ok_a = started && adc::finish(a, first_start);
                const uint32_t first_done = esp_cpu_get_cycle_count();
                const bool second_started = adc::begin(board::adc_channels[index * 2 + !swap]);
                const uint32_t second_start = esp_cpu_get_cycle_count();
                out.a_end = out.a_start + (first_done - cycles + cycles_per_tick - 1U) / cycles_per_tick;
                out.b_start = out.a_end;
                const bool output_enabled = enabled == 3 && (mask & (1U << index));
                const bool ok_b = second_started && adc::finish(b, second_start);
                out.raw_a = swap ? b : a;
                out.raw_b = swap ? a : b;
                out.b_end = out.a_start +
                            (esp_cpu_get_cycle_count() - cycles + cycles_per_tick - 1U) / cycles_per_tick;

                const auto first = swap ? out.duty_b : out.duty_a;
                const auto second = swap ? out.duty_a : out.duty_b;
                const bool window_a = !output_enabled || (out.a_start >= first + sample_guard_ticks &&
                                                          out.a_end + sample_guard_ticks <= period - first);
                const bool window_b = !output_enabled || (out.b_start >= second + sample_guard_ticks &&
                                                          out.b_end + sample_guard_ticks <= period - second);
                const bool raw_ok = ok_a && ok_b && a > 0 && b > 0 && a < 4095 && b < 4095;
                const bool same_cycle = out.cycle == d.cycle && out.b_end < period;

                out.enabled = output_enabled;
                out.valid = raw_ok && window_a && window_b && same_cycle;

                if(output_enabled && !raw_ok)
                {
                    trip(fault_code::adc_read);
                }

                if(output_enabled && raw_ok && window_a && window_b && same_cycle)
                {
                    __atomic_store_n(&last_valid_sample_us[index], out.timestamp_us, __ATOMIC_RELEASE);
                }

                __atomic_store_n(&out.sequence, ++d.sequence, __ATOMIC_RELEASE);
            }

            void IRAM_ATTR interrupt(void* arg)
            {
                uint32_t i = uintptr_t(arg);
                auto* hw = unit(i);
                const auto status = mcpwm_ll_intr_get_status(hw);
                mcpwm_ll_intr_clear_status(hw, status);
                if(status & empty_event)
                {
                    on_empty(i);
                }
                if(status & sample_event)
                {
                    on_sample(i);
                }
            }

            /**
             * @brief 每轮独占一组 MCPWM，主定时器同步该组的采样定时器
             *
             * @note 初始化后六路输出仍被强制为低电平
             */
            void init()
            {
                gpio_config_t pins{};
                for(uint32_t i = 0; i < 6; ++i)
                {
                    pins.pin_bit_mask |= 1ULL << board::pwm_pins[i];
                }
                pins.mode = GPIO_MODE_INPUT;
                pins.pull_down_en = GPIO_PULLDOWN_ENABLE;
                ESP_ERROR_CHECK(gpio_config(&pins));

                for(uint32_t i = 0; i < 2; ++i)
                {
                    auto& d = drive[i];
                    auto& timer = d.timer;
                    auto& sample_timer = d.sample_timer;
                    auto& operators = d.operators;
                    mcpwm_sync_handle_t sync;
                    mcpwm_timer_config_t config{};
                    config.group_id = i;
                    config.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
                    config.resolution_hz = 80000000;
                    config.period_ticks = period;
                    config.count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN;
                    config.intr_priority = 3;
                    ESP_ERROR_CHECK(mcpwm_new_timer(&config, &timer));

                    for(uint32_t op = 0; op < 2; ++op)
                    {
                        mcpwm_operator_config_t op_config{};
                        op_config.group_id = i;
                        op_config.intr_priority = 3;
                        ESP_ERROR_CHECK(mcpwm_new_operator(&op_config, &operators[op]));
                        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(operators[op], timer));

                        for(uint32_t j = 0; j < 2; ++j)
                        {
                            const uint8_t index = 2U * op + j;
                            if(index == 3)
                            {
                                break;
                            }
                            mcpwm_cmpr_handle_t comparator;
                            mcpwm_comparator_config_t cmp{};
                            cmp.flags.update_cmp_on_tez = true;
                            ESP_ERROR_CHECK(mcpwm_new_comparator(operators[op], &cmp, &comparator));
                            ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(comparator, neutral));

                            mcpwm_generator_config_t gen{};
                            gen.gen_gpio_num = board::pwm_pins[3 * i + index];
                            ESP_ERROR_CHECK(mcpwm_new_generator(operators[op], &gen, &d.generators[index]));
                            ESP_ERROR_CHECK(mcpwm_generator_set_force_level(d.generators[index], 0, true));
                            ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
                                d.generators[index], MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                                                                  MCPWM_TIMER_EVENT_EMPTY,
                                                                                  MCPWM_GEN_ACTION_HIGH)));
                            ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
                                d.generators[index],
                                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparator,
                                                               MCPWM_GEN_ACTION_LOW)));
                            ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
                                d.generators[index],
                                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, comparator,
                                                               MCPWM_GEN_ACTION_HIGH)));
                        }
                    }

                    mcpwm_timer_sync_src_config_t sync_config{};
                    sync_config.timer_event = MCPWM_TIMER_EVENT_EMPTY;
                    ESP_ERROR_CHECK(mcpwm_new_timer_sync_src(timer, &sync_config, &sync));
                    mcpwm_timer_sync_phase_config_t phase_config{};
                    phase_config.sync_src = sync;
                    phase_config.direction = MCPWM_TIMER_DIRECTION_UP;
                    ESP_ERROR_CHECK(mcpwm_new_timer(&config, &sample_timer));
                    phase_config.count_value = peak - neutral - sample_guard_ticks;
                    ESP_ERROR_CHECK(mcpwm_timer_set_phase_on_sync(sample_timer, &phase_config));
                    ESP_ERROR_CHECK(mcpwm_timer_enable(sample_timer));
                    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
                    ESP_ERROR_CHECK(esp_intr_alloc(i ? ETS_PWM1_INTR_SOURCE : ETS_PWM0_INTR_SOURCE,
                                                   ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM, interrupt,
                                                   (void*)i, nullptr));
                }
            }

            void start_timers()
            {
                for(auto& d : drive)
                {
                    ESP_ERROR_CHECK(mcpwm_timer_start_stop(d.sample_timer, MCPWM_TIMER_START_NO_STOP));
                    ESP_ERROR_CHECK(mcpwm_timer_start_stop(d.timer, MCPWM_TIMER_START_NO_STOP));
                }
                // 两组共享 PLL，仅在强制低电平期间按左轮计数器重装右轮。
                // 62 tick 补偿从读左计数到右组软件同步的实测时差，编译选项变化后需复测。
                auto level = portSET_INTERRUPT_MASK_FROM_ISR();
                uint32_t pos = (phase(0) + peak + 62) % period;
                mcpwm_ll_timer_set_sync_phase_direction(
                    &MCPWM1, 0, pos < peak ? MCPWM_TIMER_DIRECTION_UP : MCPWM_TIMER_DIRECTION_DOWN);
                mcpwm_ll_timer_set_sync_phase_value(&MCPWM1, 0, pos < peak ? pos : period - pos);
                mcpwm_ll_timer_trigger_soft_sync(&MCPWM1, 0);
                portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
                vTaskDelay(1);
                for(uint32_t i = 0; i < 2; ++i)
                {
                    mcpwm_ll_intr_clear_status(unit(i), empty_event | sample_event);
                    mcpwm_ll_intr_enable(unit(i), empty_event | sample_event, true);
                }
            }
        } // namespace pwm

        namespace foc
        {
            constexpr float two_pi = 6.28318530718f;
            constexpr float inv_sqrt3 = 0.57735026919f;
            struct pi_gains
            {
                float kp;
                float ki;
            };

            // 左、右轮的 d/q 轴 PI 基值，执行时统一乘以 1.4。
            constexpr pi_gains d_gains[2] = {{0.037023f, 146.37f}, {0.038313f, 151.5105f}};
            constexpr pi_gains q_gains[2] = {{0.036975f, 146.20f}, {0.03735f, 148.57f}};
            // 相电流一阶低通，按实际采样间隔换算权重。
            constexpr float current_filter_rate = 20389.584f;

            constexpr float bus_limit_ratio = 0.48f;

            constexpr uint32_t sine_table_size = 512;
            constexpr uint32_t sine_table_mask = sine_table_size - 1;
            constexpr float max_target_a = 6.0f;
            constexpr float overcurrent_a = 6.0f;

            struct state
            {
                float direction = 0.0f;
                float zero_rad = 0.0f;
                float integral_d = 0.0f;
                float integral_q = 0.0f;
                float filtered_a = 0.0f;
                float filtered_b = 0.0f;
                uint32_t last_sample_us = 0;
                bool aligned = false;
            };

            state motors[2] = {};
            DRAM_ATTR float sine_table[sine_table_size] = {};

            /**
             * @brief 归一化电角度
             *
             * @param[in] angle 输入弧度
             *
             * @return [0, 2π) 范围内的角度
             */
            float wrap(float angle)
            {
                // 单圈角度使用快速归一化，大角度保留通用处理
                if(fabsf(angle) > 64.0f)
                {
                    angle = fmodf(angle, two_pi);
                }
                else
                {
                    angle -= static_cast<int32_t>(angle * (1.0f / two_pi)) * two_pi;
                }

                if(angle < 0.0f)
                {
                    angle += two_pi;
                }

                return angle >= two_pi ? 0.0f : angle;
            }

            /**
             * @brief 通过正弦表和线性插值计算电角度的正弦、余弦
             *
             * @param[in] angle 已归一化的电角度，单位 rad，允许校准末端的 2π
             * @param[out] sn 电角度正弦
             * @param[out] cs 电角度余弦
             */
            void sincos(float angle, float& sn, float& cs)
            {
                const float position = angle * (sine_table_size / two_pi);
                const uint32_t whole = static_cast<uint32_t>(position);
                const float fraction = position - static_cast<float>(whole);
                const uint32_t index = whole & sine_table_mask;
                const uint32_t cosine = (index + sine_table_size / 4) & sine_table_mask;

                sn = sine_table[index] +
                     fraction * (sine_table[(index + 1) & sine_table_mask] - sine_table[index]);
                cs = sine_table[cosine] +
                     fraction * (sine_table[(cosine + 1) & sine_table_mask] - sine_table[cosine]);
            }

            /**
             * @brief 将 d/q 轴电压转换为三相比较值
             *
             * @param[in] vd d 轴电压
             * @param[in] vq q 轴电压
             * @param[in] cs 电角度余弦
             * @param[in] sn 电角度正弦
             * @param[in] bus 母线电压
             *
             * @return 三相 PWM 命令
             */
            pwm::command modulation(float vd, float vq, float cs, float sn, float bus)
            {
                const float alpha = vd * cs - vq * sn;
                const float beta = vd * sn + vq * cs;
                const float phase[3] = {alpha, -0.5f * alpha + 0.8660254f * beta,
                                        -0.5f * alpha - 0.8660254f * beta};

                const float high = phase[1] > phase[2] ? phase[1] : phase[2];
                const float highest = phase[0] > high ? phase[0] : high;
                const float low = phase[1] < phase[2] ? phase[1] : phase[2];
                const float lowest = phase[0] < low ? phase[0] : low;
                const float zero = -0.5f * (highest + lowest);
                pwm::command out{};
                const float scale = static_cast<float>(pwm::peak) / bus;
                uint32_t* duty[3] = {&out.duty_a, &out.duty_b, &out.duty_c};

                for(uint32_t i = 0; i < 3; ++i)
                {
                    const float value = pwm::neutral + 0.5f + (phase[i] + zero) * scale;
                    const uint32_t count = static_cast<uint32_t>(value);
                    *duty[i] = count < pwm::min_duty ? pwm::min_duty
                                                     : (count > pwm::max_duty ? pwm::max_duty : count);
                }

                const int32_t high_ab = out.duty_a > out.duty_b ? out.duty_a : out.duty_b;
                const int32_t low_ab = out.duty_a < out.duty_b ? out.duty_a : out.duty_b;
                const int32_t room =
                    (low_ab < int32_t(out.duty_c) ? low_ab : int32_t(out.duty_c)) - int32_t(pwm::min_duty);
                // 将 A、B 最大值向 36% 靠拢，留出 2 us 边沿保护，最低相仍不少于 8%。
                const int32_t cap = pwm::earliest_tick - pwm::sample_guard_ticks;
                const int32_t need = high_ab - cap;
                if(need > 0)
                {
                    const auto shift = need < room ? need : room;
                    out.duty_a -= shift;
                    out.duty_b -= shift;
                    out.duty_c -= shift;
                }
                return out;
            }

            /**
             * @brief 初始化内部 RAM 中的正弦查找表
             *
             * @note 在控制任务和 PWM 定时器启动前调用
             */
            void init()
            {
                for(uint32_t i = 0; i < sine_table_size; ++i)
                {
                    sine_table[i] = sinf(static_cast<float>(i) * (two_pi / sine_table_size));
                }
            }

            /**
             * @brief 完成本次上电的电机方向和电角度零偏标定
             *
             * @param[in] index 电机索引
             * @param[in] direction 编码器方向，取 +1 或 -1
             * @param[in] mechanical_angle_rad 电角度为零时的机械角度
             */
            void set_alignment(uint8_t index, float direction, float mechanical_angle_rad)
            {
                motors[index].direction = direction;
                motors[index].zero_rad = wrap(direction * board::pole_pairs * mechanical_angle_rad);
                motors[index].aligned = true;
            }

            /**
             * @brief 在进入正常电流环前清空 PI 积分、滤波状态及时间基准
             */
            void reset()
            {
                for(uint32_t i = 0; i < 2; ++i)
                {
                    motors[i].integral_d = 0.0f;
                    motors[i].integral_q = 0.0f;
                    motors[i].filtered_a = 0.0f;
                    motors[i].filtered_b = 0.0f;
                    motors[i].last_sample_us = 0;
                }
            }

            /**
             * @brief 处理新电流采样并计算下一个 PWM 命令
             *
             * @param[in] index 电机索引
             * @param[in] raw 双相电流样本
             * @param[in] encoder 编码器快照
             * @param[in] requested_q_a 电机坐标系 q 轴请求电流，单位 A
             * @param[in] aligning 是否采用开环校准电压
             * @param[in] align_theta 校准电角度
             * @param[in] align_voltage 校准电压
             * @param[out] measured_q_a 电机坐标系 q 轴实测电流，单位 A
             * @param[out] output PWM 命令
             *
             * @return true 成功生成命令
             * @return false 电流 PI 时间间隔或参数无效
             */
            bool update(uint8_t index, const pwm::sample& raw, const sensor::encoder_data& encoder,
                        float requested_q_a, bool aligning, float align_theta, float align_voltage,
                        float& measured_q_a, pwm::command& output)
            {
                const float bus = adc::voltage(raw.raw_bus);
                if(!isfinite(bus) || bus < 5.0f || bus > 13.0f)
                {
                    return false;
                }

                float theta = align_theta;

                if(!aligning)
                {
                    if(!motors[index].aligned)
                    {
                        return false;
                    }

                    const int32_t age =
                        static_cast<int32_t>(raw.timestamp_us - static_cast<uint32_t>(encoder.timestamp_us));
                    // 编码器和 ADC 使用同一微秒时基，允许本次编码器读数晚于采样。
                    // AS5600 与 ADC 异步，按有符号时间差将角度外推到采样点。
                    const float predicted_angle =
                        encoder.single_turn_rad + encoder.speed_rad_s * (age * 1.0e-6f);
                    theta = wrap(motors[index].direction * board::pole_pairs * predicted_angle -
                                 motors[index].zero_rad);
                }

                auto& state = motors[index];
                uint32_t dt_us = 100;
                if(!aligning)
                {
                    if(state.last_sample_us)
                    {
                        dt_us = raw.timestamp_us - state.last_sample_us;
                    }
                    state.last_sample_us = raw.timestamp_us;

                    if(dt_us == 0 || dt_us > pwm::sample_timeout_us)
                    {
                        pwm::trip(fault_code::sample_timeout);
                        return false;
                    }
                }

                const float dt = dt_us * 1.0e-6f;
                const float filter_step = dt * current_filter_rate;
                constexpr float nominal = 0.0001f * current_filter_rate;
                const float filter_weight =
                    dt_us == 100 ? nominal / (1.f + nominal) : filter_step / (1.f + filter_step);
                const float measured_a = adc::current(index * 2, raw.raw_a);
                const float measured_b = adc::current(index * 2 + 1, raw.raw_b);
                state.filtered_a += filter_weight * (measured_a - state.filtered_a);
                state.filtered_b += filter_weight * (measured_b - state.filtered_b);

                const float ia = state.filtered_a;
                const float ib = state.filtered_b;
                if(fabsf(ia) > overcurrent_a || fabsf(ib) > overcurrent_a)
                {
                    pwm::trip(fault_code::overcurrent);
                    return false;
                }

                const float beta = (ia + 2.0f * ib) * inv_sqrt3;
                float cs = 0.0f;
                float sn = 0.0f;
                sincos(theta, sn, cs);
                const float id = ia * cs + beta * sn;
                const float iq = beta * cs - ia * sn;

                measured_q_a = iq;
                float vd = align_voltage;
                float vq = 0.0f;

                if(!aligning)
                {
                    constexpr float target_d = 0.0f;
                    float target_q = requested_q_a;
                    const float disturbance = sensor::disturbance_current(index) * motors[index].direction;

                    // 只乘固定增益，沿用零目标立即撤销注入。持续补偿到零会留下可测驱动力。
                    const bool zero = target_q == 0.f;
                    const float compensation =
                        zero ? 0.f : fmaxf(-dob::limit_a, fminf(dob::limit_a, -dob::gain * disturbance));
                    target_q += compensation;
                    const float q_limit_squared = max_target_a * max_target_a - target_d * target_d;
                    if(target_q * target_q > q_limit_squared)
                    {
                        target_q = copysignf(sqrtf(fmaxf(0.0f, q_limit_squared)), target_q);
                    }
                    constexpr float gain = 1.4f;
                    const pi_gains d{d_gains[index].kp * gain, d_gains[index].ki * gain};
                    const pi_gains q{q_gains[index].kp * gain, q_gains[index].ki * gain};
                    const float error_d = target_d - id;
                    const float error_q = target_q - iq;
                    const float proportional_d = d.kp * error_d;
                    const float proportional_q = q.kp * error_q;
                    const float candidate_d = motors[index].integral_d + d.ki * dt * error_d;
                    const float candidate_q = motors[index].integral_q + q.ki * dt * error_q;

                    vd = proportional_d + candidate_d;
                    vq = proportional_q + candidate_q;
                    const float limit = bus_limit_ratio * bus;
                    const float magnitude_squared = vd * vd + vq * vq;

                    if(magnitude_squared > limit * limit)
                    {
                        const float scale = limit / sqrtf(magnitude_squared);
                        vd *= scale;
                        vq *= scale;
                        motors[index].integral_d = vd - proportional_d;
                        motors[index].integral_q = vq - proportional_q;
                    }
                    else
                    {
                        motors[index].integral_d = candidate_d;
                        motors[index].integral_q = candidate_q;
                    }
                }

                output = modulation(vd, vq, cs, sn, bus);

                output.sample_us = raw.timestamp_us;
                return true;
            }
        } // namespace foc

        constexpr uint32_t encoder_timeout_us = 1500;
        constexpr uint32_t wait_timeout_us = 10000000;
        constexpr uint32_t align_gap_us = 2000000;
        constexpr uint32_t align_lock_us = 200000;
        constexpr uint32_t align_lock_timeout_us = 600000;
        constexpr uint32_t align_sweep_us = 2400000;
        constexpr uint32_t align_settle_us = 100000;
        constexpr uint32_t align_final_us = 400000;
        constexpr uint32_t align_final_timeout_us = 700000;
        constexpr float align_voltage = 0.24f;
        constexpr float align_min_delta = 1.2f;
        constexpr float align_max_delta = 2.3f;
        constexpr float align_max_speed = 0.5f;
        constexpr float max_target_a = foc::max_target_a;

        enum class stage : uint8_t
        {
            waiting,
            lock,
            sweep,
            unwind,
            final,
            stop,
            run
        };

        struct session
        {
            stage state = stage::waiting;
            uint8_t motor = 0;
            uint64_t began_us = 0;
            uint32_t boot_us = 0;
            uint32_t seen_sequence[2] = {};
            uint64_t seen_encoder_us[2] = {};
            float start_angle = 0.0f;
            double final_angle_sum = 0.0;
            uint16_t stable_count = 0;
            uint16_t final_count = 0;
        };

        session calibration{};
        float requests_a[2]{};
        float encoder_direction[2]{};
        // 方向在上电标定后固定，两轮均完成闭环采样时一次性发布。
        uint32_t valid_motors = 0;
        portMUX_TYPE command_lock = portMUX_INITIALIZER_UNLOCKED;

        uint32_t task_ready = 0;
        uint32_t sensor_ok = 0;
        uint32_t ready = 0;

        constexpr uint32_t control_timeout_us = 20000;

        uint32_t command_time_us = 0;
        uint32_t command_watchdog_enabled = 0;

        /**
         * @brief 进入某台电机的开环锁定校准
         *
         * @param[in] index 电机索引
         * @param[in] now64 当前 64 位微秒时间
         */
        void begin_alignment(uint8_t index, uint64_t now64)
        {
            calibration.motor = index;
            calibration.state = stage::lock;
            calibration.began_us = now64;
            calibration.stable_count = 0;
            calibration.final_count = 0;
            calibration.final_angle_sum = 0.0;

            if(!pwm::start(1U << index))
            {
                pwm::trip(fault_code::alignment);
            }
        }

        float get_target(uint8_t index)
        {
            portENTER_CRITICAL(&command_lock);
            const float value = requests_a[index];
            portEXIT_CRITICAL(&command_lock);
            return value;
        }

        /**
         * @brief 检查传感器时间戳是否有效且足够新
         *
         * @param[in] encoder 编码器信息
         * @param[in] now64 当前 64 位微秒时间
         *
         * @return true 编码器数据新鲜
         */
        bool fresh(const sensor::encoder_data& encoder, uint64_t now64)
        {
            return encoder.timestamp_us != 0 && now64 >= encoder.timestamp_us &&
                   now64 - encoder.timestamp_us <= encoder_timeout_us;
        }

        /**
         * @brief 推进开机方向辨识与零偏校准状态机
         *
         * @param[in] sensors 最新编码器快照
         * @param[in] now 当前 32 位微秒时间
         * @param[in] now64 当前 64 位微秒时间
         */
        void calibrate(const sensor::package& sensors, uint32_t now, uint64_t now64)
        {
            const sensor::encoder_data encoders[2] = {sensors.left_encoder, sensors.right_encoder};

            if(calibration.state == stage::waiting)
            {
                uint16_t bus_raw = 0;
                uint32_t bus_us = 0;
                pwm::get_bus(bus_raw, bus_us);

                const bool bus_valid =
                    bus_us != 0 && pwm::now32() - bus_us <= pwm::bus_timeout_us && adc::valid_bus(bus_raw);

                if(bus_valid && sensors.imu.timestamp_us != 0 && fresh(encoders[0], now64) &&
                   fresh(encoders[1], now64))
                {
                    begin_alignment(0, now64);
                }
                else if(now - calibration.boot_us > wait_timeout_us)
                {
                    pwm::trip(bus_valid ? fault_code::sensor_timeout : fault_code::bus_voltage);
                }
                return;
            }

            if(calibration.state == stage::stop)
            {
                if(pwm::is_running() || pwm::is_requested())
                {
                    return;
                }

                if(calibration.motor == 0)
                {
                    if(now64 - calibration.began_us < align_gap_us)
                    {
                        return;
                    }

                    begin_alignment(1, now64);
                }
                else
                {
                    foc::reset();
                    calibration.state = stage::run;
                    calibration.began_us = now64;

                    if(!pwm::start(3U))
                    {
                        pwm::trip(fault_code::alignment);
                    }
                }
                return;
            }

            const uint8_t index = calibration.motor;
            const sensor::encoder_data& encoder = encoders[index];

            if(!fresh(encoder, now64))
            {
                pwm::trip(fault_code::sensor_timeout);
                return;
            }

            const bool updated = encoder.timestamp_us != calibration.seen_encoder_us[index];
            if(updated)
            {
                calibration.seen_encoder_us[index] = encoder.timestamp_us;
            }

            const uint64_t elapsed = now64 - calibration.began_us;

            if(calibration.state == stage::lock)
            {
                if(updated && elapsed >= align_settle_us)
                {
                    calibration.stable_count =
                        fabsf(encoder.speed_rad_s) < align_max_speed ? calibration.stable_count + 1U : 0U;
                }

                if(elapsed >= align_lock_us && calibration.stable_count >= 10)
                {
                    calibration.start_angle = encoder.angle_rad;
                    calibration.state = stage::sweep;
                    calibration.began_us = now64;
                }
                else if(elapsed > align_lock_timeout_us)
                {
                    pwm::trip(fault_code::alignment);
                }
            }
            else if(calibration.state == stage::sweep && elapsed >= align_sweep_us)
            {
                const float delta = encoder.angle_rad - calibration.start_angle;

                if(fabsf(delta) < align_min_delta || fabsf(delta) > align_max_delta)
                {
                    pwm::trip(fault_code::alignment);
                }
                else
                {
                    calibration.start_angle = delta > 0.0f ? 1.0f : -1.0f;
                    calibration.state = stage::unwind;
                    calibration.began_us = now64;
                }
            }
            else if(calibration.state == stage::unwind && elapsed >= align_sweep_us)
            {
                calibration.state = stage::final;
                calibration.began_us = now64;
            }
            else if(calibration.state == stage::final)
            {
                if(updated && elapsed >= align_settle_us)
                {
                    if(fabsf(encoder.speed_rad_s) < align_max_speed)
                    {
                        calibration.final_angle_sum += encoder.angle_rad;
                        ++calibration.final_count;
                    }
                    else
                    {
                        calibration.final_angle_sum = 0.0;
                        calibration.final_count = 0;
                    }
                }

                if(elapsed >= align_final_us && calibration.final_count >= 10)
                {
                    const float final_angle =
                        static_cast<float>(calibration.final_angle_sum / calibration.final_count);
                    foc::set_alignment(index, calibration.start_angle, final_angle);
                    pwm::stop();
                    calibration.state = stage::stop;
                    calibration.began_us = now64;
                }
                else if(elapsed > align_final_timeout_us)
                {
                    pwm::trip(fault_code::alignment);
                }
            }
        }

        /**
         * @brief 处理单个电机的新 ADC 样本并提交 FOC 命令
         *
         * @param[in] index 电机索引
         * @param[in] sample 最新电流样本
         * @param[in] encoder 最新编码器数据
         */
        void process_sample(uint8_t index, const pwm::sample& sample, const sensor::encoder_data& encoder)
        {
            if(!pwm::is_running() || !sample.valid)
            {
                return;
            }

            if(pwm::now32() - sample.timestamp_us > pwm::sample_timeout_us)
            {
                pwm::trip(fault_code::sample_timeout);
                return;
            }

            uint16_t bus_raw = 0;
            uint32_t bus_stamp = 0;
            pwm::get_bus(bus_raw, bus_stamp);

            if(bus_stamp == 0 || pwm::now32() - bus_stamp > pwm::bus_timeout_us)
            {
                pwm::trip(fault_code::bus_stale);
                return;
            }

            if(!adc::valid_bus(sample.raw_bus))
            {
                pwm::trip(fault_code::bus_voltage);
                return;
            }

            const bool aligning = calibration.state == stage::lock || calibration.state == stage::sweep ||
                                  calibration.state == stage::unwind || calibration.state == stage::final;

            if(aligning && index != calibration.motor)
            {
                return;
            }

            if(!aligning && calibration.state != stage::run)
            {
                return;
            }

            float theta = 0.0f;
            float voltage = 0.0f;

            if(aligning)
            {
                const uint32_t elapsed = sample.timestamp_us - static_cast<uint32_t>(calibration.began_us);

                if(calibration.state == stage::sweep || calibration.state == stage::unwind)
                {
                    const float progress = fminf(static_cast<float>(elapsed) / align_sweep_us, 1.0f);
                    const float rotation = calibration.state == stage::sweep ? progress : 1.0f - progress;
                    theta = 2.0f * foc::two_pi * rotation;
                    voltage = align_voltage;
                }
                else if(calibration.state == stage::lock)
                {
                    voltage = align_voltage * fminf(static_cast<float>(elapsed) / 50000.0f, 1.0f);
                }
                else
                {
                    voltage = align_voltage;
                }
            }

            float measured_q_a;
            pwm::command output{};

            auto target = get_target(index);
            if(!foc::update(index, sample, encoder, target, aligning, theta, voltage, measured_q_a, output))
            {
                pwm::trip(fault_code::sample_timeout);
                return;
            }

            pwm::set_command(index, output);
            if(!aligning)
            {
                // 编码器坐标的加速度输入必须来自实测 Iq，扰动补偿再乘同一方向回到电机坐标。
                const float direction = foc::motors[index].direction;
                sensor::set_motor_current(index, direction * measured_q_a);
                if(!(valid_motors & (1U << index)))
                {
                    encoder_direction[index] = direction;
                    valid_motors |= 1U << index;
                    if(valid_motors == 3)
                    {
                        __atomic_store_n(&ready, 1U, __ATOMIC_RELEASE);
                    }
                }
            }
        }

        /**
         * @brief 唯一的 Sensor 与双电机 FOC 控制任务
         *
         * @param[in] arg 未使用
         */
        void task(void*)
        {
            // 固定硬件的 PVCC 门控；PWM 在初始化期间保持强制低电平
            pwm::init();
            ESP_ERROR_CHECK(gpio_set_direction(board::drive_enable, GPIO_MODE_OUTPUT));
            ESP_ERROR_CHECK(gpio_set_level(board::drive_enable, 1));
            vTaskDelay(pdMS_TO_TICKS(10));

            adc::init();
            foc::init();

            const bool ok = sensor::init();
            if(ok)
            {
                pwm::start_timers();
            }
            __atomic_store_n(&sensor_ok, ok ? 1U : 0U, __ATOMIC_RELEASE);
            __atomic_store_n(&task_ready, 1U, __ATOMIC_RELEASE);

            if(!ok)
            {
                pwm::trip(fault_code::sensor_init);
                vTaskDelete(nullptr);
                return;
            }

            calibration.began_us = esp_timer_get_time();
            calibration.boot_us = static_cast<uint32_t>(calibration.began_us);

            while(true)
            {
                const bool running = calibration.state == stage::run;
                sensor::encoder_data encoders[2];
                if(running)
                {
                    sensor::get_encoders(encoders);
                }
                else
                {
                    sensor::poll(!pwm::is_requested());
                    sensor::package sensors{};
                    sensor::get_package(sensors);
                    encoders[0] = sensors.left_encoder;
                    encoders[1] = sensors.right_encoder;

                    if(pwm::get_fault_code() == fault_code::none)
                    {
                        const uint64_t now = esp_timer_get_time();
                        calibrate(sensors, static_cast<uint32_t>(now), now);
                    }
                }

                const uint64_t now64 = esp_timer_get_time();
                const uint32_t now = static_cast<uint32_t>(now64);
                pwm::heartbeat(now);

                if(running && pwm::is_requested() && pwm::get_fault_code() == fault_code::none)
                {
                    const uint32_t active = __atomic_load_n(&pwm::mask, __ATOMIC_ACQUIRE);
                    for(uint8_t index = 0; index < 2; ++index)
                    {
                        if((active & (1U << index)) && !fresh(encoders[index], now64))
                        {
                            pwm::trip(fault_code::sensor_timeout);
                            break;
                        }
                    }
                }

                if(calibration.state == stage::run && pwm::get_fault_code() == fault_code::none &&
                   __atomic_load_n(&command_watchdog_enabled, __ATOMIC_ACQUIRE) != 0)
                {
                    const auto stamp = __atomic_load_n(&command_time_us, __ATOMIC_ACQUIRE);
                    if(int32_t(now - stamp) > int32_t(control_timeout_us))
                    {
                        pwm::trip(fault_code::command_timeout);
                    }
                }

                for(uint8_t index = 0; index < 2; ++index)
                {
                    pwm::sample sample{};
                    if(!pwm::get_sample(index, calibration.seen_sequence[index], sample))
                    {
                        continue;
                    }

                    calibration.seen_sequence[index] = sample.sequence;

                    if(!sample.enabled || !pwm::is_running())
                    {
                        continue;
                    }

                    const uint64_t sample_now_us = esp_timer_get_time();
                    const uint32_t sample_age_us = static_cast<uint32_t>(sample_now_us) - sample.timestamp_us;

                    if(pwm::get_fault_code() != fault_code::none || sample_now_us < sample_age_us ||
                       sample_now_us - sample_age_us < calibration.began_us)
                    {
                        continue;
                    }

                    const sensor::encoder_data& encoder = encoders[index];

                    if(!fresh(encoder, now64))
                    {
                        pwm::trip(fault_code::sensor_timeout);
                        break;
                    }

                    process_sample(index, sample, encoder);
                }

                if(running)
                {
                    if(!pwm::is_running())
                    {
                        sensor::set_motor_current(0, 0.0f);
                        sensor::set_motor_current(1, 0.0f);
                    }
                    // 另一轮已到样时先返回处理，避免两次总线收尾叠到一次 FOC 之前。
                    if(__atomic_load_n(&pwm::drive[0].latest.sequence, __ATOMIC_ACQUIRE) !=
                           calibration.seen_sequence[0] ||
                       __atomic_load_n(&pwm::drive[1].latest.sequence, __ATOMIC_ACQUIRE) !=
                           calibration.seen_sequence[1])
                    {
                        continue;
                    }
                    sensor::poll(!pwm::is_requested());
                }
            }
        }
    } // namespace

    /**
     * @brief 在 Core 1 创建唯一电机任务，启动采样和上电标定。
     *
     * @return 任务与传感器初始化成功时返回 true，标定完成后才可发布电流。
     */
    bool init()
    {

        if(xTaskCreatePinnedToCore(task, "motor_control", 5120, nullptr, 5, nullptr, 1) != pdPASS)
        {
            gpio_set_level(board::drive_enable, 0);
            return false;
        }

        while(!__atomic_load_n(&task_ready, __ATOMIC_ACQUIRE))
        {
            vTaskDelay(1);
        }

        if(!__atomic_load_n(&sensor_ok, __ATOMIC_ACQUIRE))
        {
            gpio_set_level(board::drive_enable, 0);
            return false;
        }

        return true;
    }

    /**
     * @brief 将左右轮请求和时间戳作为一笔命令发布给 Core 1；首次成功后需在 20 ms 内续发。
     * @param left_a 左轮请求电流，单位 A，前进为正。
     * @param right_a 右轮请求电流，单位 A，前进为正。
     * @return 两轮均已接收返回 true；未就绪、故障或请求越界返回 false。
     */
    bool set_iq(float left_a, float right_a)
    {
        if(!isfinite(left_a) || !isfinite(right_a) || fabsf(left_a) > max_target_a ||
           fabsf(right_a) > max_target_a || !__atomic_load_n(&ready, __ATOMIC_ACQUIRE) ||
           pwm::get_fault_code() != fault_code::none)
        {
            return false;
        }
        portENTER_CRITICAL(&command_lock);
        requests_a[0] = board::forward_sign[0] * left_a;
        requests_a[1] = board::forward_sign[1] * right_a;
        __atomic_store_n(&command_time_us, pwm::now32(), __ATOMIC_RELEASE);
        __atomic_store_n(&command_watchdog_enabled, 1U, __ATOMIC_RELEASE);
        portEXIT_CRITICAL(&command_lock);
        return true;
    }

    /**
     * @brief 锁存平衡控制故障并立即关闭全部 PWM 输出
     *
     * @note 故障锁存后需要重启系统才能重新运行电机
     */
    void emergency_stop()
    {
        pwm::trip(fault_code::emergency_stop);
    }

    /**
     * @brief 两轮首次有效闭环采样后，读取本次标定的编码器方向。
     * @param[out] direction 左右轮编码器相对车体前进方向的符号，各为 ±1。
     * @return 两轮已就绪且未锁存故障时返回 true。
     */
    bool get_directions(float (&direction)[2])
    {
        if(!__atomic_load_n(&ready, __ATOMIC_ACQUIRE) || pwm::get_fault_code() != fault_code::none)
        {
            return false;
        }
        for(uint8_t i = 0; i < 2; ++i)
        {
            direction[i] = board::forward_sign[i] * encoder_direction[i];
        }
        return true;
    }
} // namespace motor
