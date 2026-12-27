#include "motor.h"
#include "dob.h"
#include <type_traits>
#include "esp_private/esp_clk.h"
#include "soc/rtc_cntl_reg.h"

#include "timing.h"
#ifdef FOC_BENCH
#include "current_probe.h"
#endif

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

#include <cstdio>
#ifdef FOC_BENCH
#include "low.h"
#endif

namespace adc
{
    namespace
    {
        constexpr uint32_t CPU_MHZ = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
        constexpr uint32_t BASELINE_COUNT = 512;
        constexpr adc_channel_t CHANNEL[5] = {ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3, ADC_CHANNEL_4,
                                              ADC_CHANNEL_0};

        adc_oneshot_unit_handle_t handle = nullptr;
        uint16_t voltage_mv[4096] = {};
        float offset_V[4] = {};
        uint16_t bus_low = 0;
        uint16_t bus_high = 4095;
    } // namespace

    bool read(adc_channel_t channel, uint16_t &raw);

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
            ESP_ERROR_CHECK(adc_oneshot_config_channel(handle, CHANNEL[ch], &config));
        }

        // ESP32-S3 的 ADC1 通道在相同衰减和位宽下共用电压校准表
        adc_cali_curve_fitting_config_t cal_config{};
        cal_config.unit_id = ADC_UNIT_1;
        cal_config.chan = CHANNEL[0];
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
        for(auto ch : CHANNEL)
        {
            int raw;
            ESP_ERROR_CHECK(adc_oneshot_read(handle, ch, &raw));
        }
        // S3 RTC ADC1 连续供电。三个放大器等待字段从 10 改为 1。
        // SAR 分频字段 0 配合 sample cycle 2，母线跳变后的首读见台架扫描。
        adc_ll_set_sar_clk_div(ADC_UNIT_1, 0);
        SENS.sar_amp_ctrl1.val = 0x10001;
        SENS.sar_amp_ctrl2.sar_amp_wait3 = 1;
        adc_ll_set_sample_cycle(2);
        for(uint32_t n = 0; n < BASELINE_COUNT; ++n)
        {
            for(uint32_t ch = 0; ch < 4; ++ch)
            {
                uint16_t raw;
                ESP_ERROR_CHECK(read(CHANNEL[ch], raw) ? ESP_OK : ESP_ERR_TIMEOUT);
                offset_V[ch] += voltage_mv[raw] * (0.001f / BASELINE_COUNT);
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
            if(esp_cpu_get_cycle_count() - idle >= CPU_MHZ * 20 && SENS.sar_slave_addr1.meas_status != 0)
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

    inline bool finish(uint16_t &raw, uint32_t start)
    {
        for(;;)
        {
            const uint32_t result = SENS.sar_meas1_ctrl2.val;
            if(result & SENS_MEAS1_DONE_SAR)
            {
                raw = result & SENS_MEAS1_DATA_SAR_M;
                return true;
            }
            if(esp_cpu_get_cycle_count() - start >= CPU_MHZ * 20 && !SENS.sar_meas1_ctrl2.meas1_done_sar)
                return false;
        }
    }

    bool IRAM_ATTR read(adc_channel_t channel, uint16_t &raw)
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

#ifdef FOC_CHARACTERIZE
#include "adc_scan.inc"
#endif
    bool IRAM_ATTR valid_bus(uint16_t raw)
    {
        return raw >= bus_low && raw <= bus_high;
    }

    /**
     * @brief 转换一相电流
     *
     * @param[in] channel 电流 ADC 通道索引 0–3
     * @param[in] raw ADC 原始值
     * @param[in] index 电机索引
     *
     * @return 测量电流，单位 A
     */
    float current(uint32_t channel, uint16_t raw, uint32_t index)
    {
        constexpr float GAIN[2] = {-4.0f, -4.0f};
        return (voltage_mv[raw] * 0.001f - offset_V[channel]) * GAIN[index];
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
    constexpr uint32_t PERIOD = 8000;
    constexpr uint32_t CYCLES_PER_TICK = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ / 80;
    constexpr uint32_t NEUTRAL = 2000;
    constexpr uint32_t PEAK = PERIOD / 2;
    constexpr uint32_t SAMPLE_TIMER_INDEX = 1;
    constexpr int32_t SAMPLE_GUARD_TICKS = 160;
    // 按实测每相约 3.5 us 安排时隙，实际开始及结束仍逐相验窗。
    constexpr int32_t CONVERSION_TICKS = 280;
    constexpr int32_t SAMPLE_LATENCY_TICKS = 160;
    constexpr unsigned ADVANCE_TICKS = 3540; // 44.25 us，给最窄相预留中断响应时间
    constexpr uint32_t SAMPLE_TIMEOUT_US = 1000;
    // 样本间隔上限之外，给 FOC 运算和下一次影子寄存器提交各留一个 PWM 周期。
    constexpr uint32_t PWM_COMMAND_TIMEOUT_US = SAMPLE_TIMEOUT_US + 2U * (PERIOD / 80U);
    constexpr uint32_t BUS_TIMEOUT_US = 5000;

    struct sample
    {
        uint32_t timestamp_us = 0;
        uint32_t cycle = 0;
        uint32_t sequence = 0;
        uint32_t raw_a = 0;
        uint32_t raw_b = 0;
        uint32_t raw_bus = 0;
        uint32_t duty_a = NEUTRAL;
        uint32_t duty_b = NEUTRAL;
        uint32_t a_start = 0;
        uint32_t a_end = 0;
        uint32_t b_start = 0;
        uint32_t b_end = 0;
        uint32_t flags = 0;
    };

    struct command
    {
        uint32_t sample_us = 0;
#ifdef FOC_BENCH
        uint32_t command_seq = 0;
#endif
        uint32_t duty_a = NEUTRAL;
        uint32_t duty_b = NEUTRAL;
        uint32_t duty_c = NEUTRAL;
    };

    namespace
    {
        constexpr int32_t PINS[6] = {35, 34, 33, 12, 11, 10};

        struct Drive
        {
            mcpwm_timer_handle_t timer, sample_timer;
            mcpwm_oper_handle_t operators[2];
            mcpwm_gen_handle_t generators[3];
            command queued, applied;
            sample latest;
            uint32_t trigger, planned, cycle, sequence;
        };
        Drive drive[2]{};
        inline mcpwm_dev_t *unit(unsigned i)
        {
            return i ? &MCPWM1 : &MCPWM0;
        }
        constexpr uint32_t ZERO = MCPWM_LL_EVENT_TIMER_EMPTY(0);
        constexpr uint32_t SAMPLE = MCPWM_LL_EVENT_TIMER_FULL(SAMPLE_TIMER_INDEX);
    } // namespace
#ifdef FOC_BENCH
    unsigned decimation = 1;
    unsigned mode = 3;
#else
    constexpr unsigned decimation = 1;
    constexpr unsigned mode = 3;
#endif
    namespace
    {

        uint32_t wanted = 0;
        uint32_t enabled = 0;
        uint32_t pending = 0;
        uint32_t mask = 0;

        uint32_t heartbeat_us = 0;
        uint32_t last_valid_sample_us[2] = {};
        uint32_t bus_raw = 0;
        uint32_t bus_us = 0;

        uint32_t fault = 0;
        uint32_t fault_motor = 0xFF;
        uint32_t fault_raw_a = 0;
        uint32_t fault_raw_b = 0;
        uint32_t fault_us = 0;
        uint32_t fault_source = 0;
        uint32_t fault_detail_us = 0;
        uint32_t fault_adc_age_us = 0;
        uint32_t fault_heartbeat_age_us = 0;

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
        uint32_t IRAM_ATTR phase(unsigned i)
        {
            mcpwm_timer_status_reg_t status{};
            status.val = unit(i)->timer[0].timer_status.val;
            const uint32_t value = status.timer_direction ? PERIOD - status.timer_value : status.timer_value;
            return value % PERIOD;
        }

    } // namespace

    void IRAM_ATTR stop()
    {
        __atomic_store_n(&wanted, 0U, __ATOMIC_RELEASE);
        for(auto &d : drive)
            for(auto gen : d.generators)
                mcpwm_generator_set_force_level(gen, 0, true);
        __atomic_store_n(&enabled, 0U, __ATOMIC_RELEASE);
        __atomic_store_n(&pending, 0U, __ATOMIC_RELEASE);
    }

    /**
     * @brief 锁存首个故障并立即停机
     *
     * @param[in] code 故障类型
     * @param[in] index 故障电机索引，0xFF 为公共故障
     * @param[in] raw_a 第一相 ADC 原始值
     * @param[in] raw_b 第二相 ADC 原始值
     * @param[in] source 触发故障的采样或执行阶段
     * @param[in] detail_us 对应触发条件的时间值
     */
    void IRAM_ATTR trip(motor::fault_code code, uint8_t index = 0xFF, uint16_t raw_a = 0, uint16_t raw_b = 0,
                        motor::fault_source source = motor::fault_source::NONE, uint32_t detail_us = 0)
    {
        uint32_t expected = 0;

        if(__atomic_compare_exchange_n(&fault, &expected, static_cast<uint32_t>(code), false,
                                       __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        {
            __atomic_store_n(&fault_motor, index, __ATOMIC_RELAXED);
            __atomic_store_n(&fault_raw_a, raw_a, __ATOMIC_RELAXED);
            __atomic_store_n(&fault_raw_b, raw_b, __ATOMIC_RELAXED);
            const uint32_t now = now32();
            __atomic_store_n(&fault_source, static_cast<uint32_t>(source), __ATOMIC_RELAXED);
            __atomic_store_n(&fault_detail_us, detail_us, __ATOMIC_RELAXED);
            __atomic_store_n(&fault_adc_age_us,
                             index < 2 ? now - __atomic_load_n(&last_valid_sample_us[index], __ATOMIC_ACQUIRE)
                                       : 0,
                             __ATOMIC_RELAXED);
            __atomic_store_n(&fault_heartbeat_age_us, now - __atomic_load_n(&heartbeat_us, __ATOMIC_ACQUIRE),
                             __ATOMIC_RELAXED);
            __atomic_store_n(&fault_us, now, __ATOMIC_RELEASE);
        }

        stop();
    }

    /**
     * @brief 获取当前锁存故障
     *
     * @return 故障代码，NONE 表示无故障
     */
    motor::fault_code get_fault_code()
    {
        return static_cast<motor::fault_code>(__atomic_load_n(&fault, __ATOMIC_ACQUIRE));
    }

    /**
     * @brief 导出故障快照
     *
     * @return 已锁存的故障信息
     */
    motor::fault_info get_fault()
    {
        motor::fault_info out{};
        out.code = get_fault_code();
        out.active = out.code != motor::fault_code::NONE;
        out.motor_index = __atomic_load_n(&fault_motor, __ATOMIC_RELAXED);
        out.raw_a = __atomic_load_n(&fault_raw_a, __ATOMIC_RELAXED);
        out.raw_b = __atomic_load_n(&fault_raw_b, __ATOMIC_RELAXED);
        out.source = static_cast<motor::fault_source>(__atomic_load_n(&fault_source, __ATOMIC_RELAXED));
        out.detail_us = __atomic_load_n(&fault_detail_us, __ATOMIC_RELAXED);
        out.adc_age_us = __atomic_load_n(&fault_adc_age_us, __ATOMIC_RELAXED);
        out.heartbeat_age_us = __atomic_load_n(&fault_heartbeat_age_us, __ATOMIC_RELAXED);

        const uint32_t stamp = __atomic_load_n(&fault_us, __ATOMIC_ACQUIRE);

        if(stamp != 0)
        {
            const uint64_t now = static_cast<uint64_t>(esp_timer_get_time());
            const uint32_t age = static_cast<uint32_t>(now) - stamp;
            out.timestamp_us = now >= age ? now - age : 0;
        }

        return out;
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
           get_fault_code() != motor::fault_code::NONE)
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
    void get_bus(uint16_t &raw, uint32_t &stamp_us)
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
    bool get_sample(uint32_t index, uint32_t seen, sample &out)
    {
        const auto &value = drive[index].latest;
        if(__atomic_load_n(&value.sequence, __ATOMIC_ACQUIRE) == seen)
            return false;
        const auto level = portSET_INTERRUPT_MASK_FROM_ISR();
        out = value;
        portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
        return true;
    }

    // 优先采集低侧窗口较窄的相，给第二相留出足够的下降沿余量。
    inline bool reverse(const command &cmd)
    {
#ifdef FOC_BENCH
        if(low::force_b)
            return true;
#endif
        return (mode & 2) && cmd.duty_b > cmd.duty_a;
    }

    void IRAM_ATTR write_shadow(unsigned i, const command &value)
    {
        auto *hw = unit(i);
        auto &d = drive[i];
        const bool swap = reverse(value);
        int a = swap ? value.duty_b : value.duty_a;
        int b = swap ? value.duty_a : value.duty_b;
        int lower = (a > b - CONVERSION_TICKS ? a : b - CONVERSION_TICKS) + SAMPLE_GUARD_TICKS;
        int upper_a = PERIOD - a - SAMPLE_GUARD_TICKS - CONVERSION_TICKS;
        int upper_b = PERIOD - b - SAMPLE_GUARD_TICKS - 2 * CONVERSION_TICKS;
        int upper = (upper_a < upper_b ? upper_a : upper_b) - SAMPLE_LATENCY_TICKS;
        int trigger = lower <= upper ? lower : (lower + upper) / 2;
        // 限制提前量，避免左右两组的 ADC 时隙相撞，1600 tick = 20 us。
        const int earliest = timing::floor_ticks;
        if(trigger < earliest && upper >= earliest)
            trigger = earliest;
        // 高调制先发中断，等主计数器进入有效低侧窗口再发起转换。
#ifdef FOC_BENCH
        if(!low::old_window)
#endif
            if(trigger > int(ADVANCE_TICKS))
                trigger = ADVANCE_TICKS;
        // S3 的 GEN_TSTMP 仅低 16 位有效。整字写避免三次 APB 读改写。
        hw->operators[0].timestamp[0].val = value.duty_a;
        hw->operators[0].timestamp[1].val = value.duty_b;
        hw->operators[1].timestamp[0].val = value.duty_c;
        mcpwm_ll_timer_set_sync_phase_value(hw, SAMPLE_TIMER_INDEX, PEAK - trigger);
        d.trigger = trigger;
        d.queued = value;
    }

    // 同核直接写下一 TEZ 的影子寄存器，三相与下一周期采样计划一起发布。
    void set_command(uint32_t index, const command &value)
    {
        // 离 TEZ 不足 5 us 时，等待锁存后再整组写入，不丢掉迟到命令。
        for(;;)
        {
            const auto level = portSET_INTERRUPT_MASK_FROM_ISR();
            const auto begin = phase(index);
            if(begin >= 7600 || (mcpwm_ll_intr_get_status(unit(index)) & ZERO))
            {
                portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
                if(timing::measuring())
                    ++timing::deadline;
                while(phase(index) >= 7600)
                {
                }
                continue;
            }
            if(timing::measuring() && drive[index].queued.sample_us != drive[index].applied.sample_us)
                ++timing::overwritten[index];
            write_shadow(index, value);
            const auto end = phase(index);
#ifdef FOC_BENCH
            if(low::active == 3)
            {
                auto *p = low::path(value.command_seq);
                if(p && !p->side[index].written)
                    p->side[index].written = now32();
            }
#endif
            portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
            if(end < begin || end > 7840)
                trip(motor::fault_code::PWM_UPDATE);
            timing::record(timing::WRITE, (end - begin + 4) / 8);
            timing::record(timing::MARGIN, (PERIOD - end) / 80);
            timing::record(timing::PUBLISH_L + index, now32() - value.sample_us);
            if(timing::measuring() && PERIOD - end < timing::min_margin)
                timing::min_margin = PERIOD - end;
            return;
        }
    }

    void IRAM_ATTR on_empty(unsigned index)
    {
        auto &d = drive[index];
        const uint32_t now = now32();
        ++d.cycle;
        if(d.queued.sample_us && d.applied.sample_us != d.queued.sample_us && timing::measuring())
        {
            const auto delay = now - d.queued.sample_us - (phase(index) + 40) / 80;
            timing::record(timing::LATCH_L + index, delay);
            ++timing::wheel[index].late[delay < 300 ? delay / 100 : 3];
        }
#ifdef FOC_BENCH
        if(low::active == 3 && d.queued.command_seq != d.applied.command_seq)
            low::latch(index, d.queued.command_seq, now - (phase(index) + 40) / 80);
#endif
        d.applied = d.queued;
        d.planned = d.trigger;
        const unsigned bit = 1U << index;
        if(wanted && !(enabled & bit))
        {
            if(pending & bit)
                __atomic_fetch_or(&enabled, bit, __ATOMIC_RELEASE);
            else
            {
                // 下一零点同时装入中性比较值和强制释放，标定时另一组仍拉低。
                write_shadow(index, command{});
                for(unsigned op = 0; op < 2; ++op)
                {
                    auto &reg = unit(index)->operators[op].gen_force;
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
           now - d.applied.sample_us > PWM_COMMAND_TIMEOUT_US)
            trip(motor::fault_code::SAMPLE_TIMEOUT, index, 0, 0, motor::fault_source::PWM_COMMAND,
                 now - d.applied.sample_us);
        if(index)
            return;
        if(timing::measuring() && (d.cycle % 10) == 0)
        {
            auto a = phase(0), b = phase(1), c = phase(0);
            const unsigned mid = a + (c + PERIOD - a) % PERIOD / 2;
            const int error = int((b + 2 * PERIOD - mid) % PERIOD) - 4000;
            if(error < timing::phase_min)
                timing::phase_min = error;
            if(error > timing::phase_max)
                timing::phase_max = error;
            timing::record(timing::OFFSET, error + 128);
        }
        if(wanted)
        {
            if(static_cast<int32_t>(now - __atomic_load_n(&heartbeat_us, __ATOMIC_ACQUIRE)) > 3000)
            {
                trip(motor::fault_code::TASK_TIMEOUT);
            }
            else if(now - __atomic_load_n(&bus_us, __ATOMIC_ACQUIRE) > BUS_TIMEOUT_US)
            {
                trip(motor::fault_code::BUS_STALE);
            }
            else if(enabled)
            {
                const uint32_t active = __atomic_load_n(&mask, __ATOMIC_ACQUIRE);

                for(uint32_t i = 0; i < 2; ++i)
                {
                    if((active & (1U << i)) && now - last_valid_sample_us[i] > SAMPLE_TIMEOUT_US)
                    {
                        trip(motor::fault_code::SAMPLE_TIMEOUT, i, 0, 0, motor::fault_source::ADC_INTERVAL,
                             now - last_valid_sample_us[i]);
                        break;
                    }
                }
            }
        }

#ifdef FOC_BENCH
        if(low::raw_scan)
            return;
#endif
        static uint32_t divider = 0;

        if(++divider >= 10)
        {
            divider = 0;
            uint16_t raw = 0;

            if(adc::read(ADC_CHANNEL_0, raw))
            {
                __atomic_store_n(&bus_raw, raw, __ATOMIC_RELEASE);
                __atomic_store_n(&bus_us, now32(), __ATOMIC_RELEASE);

                if(enabled && !adc::valid_bus(raw))
                {
                    trip(motor::fault_code::BUS_VOLTAGE);
                }
            }
            else if(enabled)
            {
                trip(motor::fault_code::ADC_READ);
            }
        }
    }

    void IRAM_ATTR on_sample(unsigned index)
    {
        auto &d = drive[index];
#ifdef FOC_BENCH
        if(low::raw_scan)
            return;
#endif
        if(decimation == 2 && (d.cycle & 1))
            return;
        auto &out = d.latest;
        const bool swap = reverse(d.applied);
        if(d.planned == ADVANCE_TICKS)
        {
            const unsigned first = swap ? d.applied.duty_b : d.applied.duty_a;
            unsigned tick = phase(index);
            while(tick >= ADVANCE_TICKS && tick < first + SAMPLE_GUARD_TICKS)
                tick = phase(index);
        }
        out.timestamp_us = now32();
        out.a_start = phase(index);
        const uint32_t cycles = esp_cpu_get_cycle_count();
        const bool started = adc::begin(adc::CHANNEL[index * 2 + swap]);
        const uint32_t first_start = esp_cpu_get_cycle_count();
        // SAR 转换期间整理本周期占空比及母线快照，不插入可能抢占的工作。
        out.cycle = d.cycle;
        out.duty_a = d.applied.duty_a;
        out.duty_b = d.applied.duty_b;
        out.raw_bus = __atomic_load_n(&bus_raw, __ATOMIC_ACQUIRE);
        uint16_t a = 0, b = 0;
        const bool ok_a = started && adc::finish(a, first_start);
        const uint32_t first_done = esp_cpu_get_cycle_count();
        const bool second_started = adc::begin(adc::CHANNEL[index * 2 + !swap]);
        const uint32_t second_start = esp_cpu_get_cycle_count();
        out.a_end = out.a_start + (first_done - cycles + CYCLES_PER_TICK - 1U) / CYCLES_PER_TICK;
        out.b_start = out.a_end;
        const bool output_enabled = enabled == 3 && (mask & (1U << index));
        const bool ok_b = second_started && adc::finish(b, second_start);
        out.raw_a = swap ? b : a;
        out.raw_b = swap ? a : b;
        out.b_end =
            out.a_start + (esp_cpu_get_cycle_count() - cycles + CYCLES_PER_TICK - 1U) / CYCLES_PER_TICK;

        const auto first = swap ? out.duty_b : out.duty_a;
        const auto second = swap ? out.duty_a : out.duty_b;
        const bool window_a = !output_enabled || (out.a_start >= first + SAMPLE_GUARD_TICKS &&
                                                  out.a_end + SAMPLE_GUARD_TICKS <= PERIOD - first);
        const bool window_b = !output_enabled || (out.b_start >= second + SAMPLE_GUARD_TICKS &&
                                                  out.b_end + SAMPLE_GUARD_TICKS <= PERIOD - second);
        const bool raw_ok = ok_a && ok_b && a > 0 && b > 0 && a < 4095 && b < 4095;
        const bool same_cycle = out.cycle == d.cycle && out.b_end < PERIOD;

        out.flags = (output_enabled ? 1U : 0U) | (ok_a ? 2U : 0U) | (ok_b ? 4U : 0U) | (window_a ? 8U : 0U) |
                    (window_b ? 16U : 0U) | (same_cycle ? 32U : 0U);

        if(output_enabled && !raw_ok)
        {
            trip(motor::fault_code::ADC_READ, index, a, b);
        }

        if(output_enabled && raw_ok && window_a && window_b && same_cycle)
        {
            __atomic_store_n(&last_valid_sample_us[index], out.timestamp_us, __ATOMIC_RELEASE);
        }

        if(timing::measuring() && output_enabled)
        {
            timing::adc_core = xPortGetCoreID();
            timing::record(timing::ADC_L + index, (out.b_end - out.a_start + 4) / 8);
            timing::record(timing::SKEW_L + index, (out.a_end - out.a_start + 4) / 8);
            timing::record(timing::IRQ_L + index, (out.a_start - d.planned + 4) / 8);
            timing::record(timing::PHASE_L + index, out.a_start / 80);
            auto &w = timing::wheel[index];
            unsigned duty = out.duty_a > out.duty_b ? out.duty_a : out.duty_b;
            ++w.band[duty / 400];
            if(out.flags != 63)
            {
                ++w.bad[duty / 400];
                if(++w.streak > w.longest)
                    w.longest = w.streak;
            }
            else
                w.streak = 0;
        }
        __atomic_store_n(&out.sequence, ++d.sequence, __ATOMIC_RELEASE);
    }

    void IRAM_ATTR interrupt(void *arg)
    {
        const bool measure = timing::measuring();
        unsigned start = measure ? esp_cpu_get_cycle_count() : 0;
        unsigned i = uintptr_t(arg);
        auto *hw = unit(i);
        const auto status = mcpwm_ll_intr_get_status(hw);
        mcpwm_ll_intr_clear_status(hw, status);
        if(status & ZERO)
            on_empty(i);
        if(status & SAMPLE)
            on_sample(i);
        if(measure && (status & SAMPLE) && (status & ZERO))
            ++timing::merged;
        if(measure)
        {
            auto cycles = esp_cpu_get_cycle_count() - start;
            timing::isr_cycles += cycles;
            __atomic_store_n(&timing::irq_clock, uint32_t(timing::isr_cycles), __ATOMIC_RELAXED);
            if(status & SAMPLE)
                timing::adc_cycles += cycles;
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
            pins.pin_bit_mask |= 1ULL << PINS[i];
        }
        pins.mode = GPIO_MODE_INPUT;
        pins.pull_down_en = GPIO_PULLDOWN_ENABLE;
        ESP_ERROR_CHECK(gpio_config(&pins));

        for(unsigned i = 0; i < 2; ++i)
        {
            auto &d = drive[i];
            auto &timer = d.timer;
            auto &sample_timer = d.sample_timer;
            auto &operators = d.operators;
            mcpwm_sync_handle_t sync;
            mcpwm_timer_config_t config{};
            config.group_id = i;
            config.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
            config.resolution_hz = 80000000;
            config.period_ticks = PERIOD;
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
                    const uint32_t index = 2U * op + j;
                    if(index == 3)
                        break;
                    mcpwm_cmpr_handle_t comparator;
                    mcpwm_comparator_config_t cmp{};
                    cmp.flags.update_cmp_on_tez = true;
                    ESP_ERROR_CHECK(mcpwm_new_comparator(operators[op], &cmp, &comparator));
                    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(comparator, NEUTRAL));

                    mcpwm_generator_config_t gen{};
                    gen.gen_gpio_num = PINS[3 * i + index];
                    ESP_ERROR_CHECK(mcpwm_new_generator(operators[op], &gen, &d.generators[index]));
                    ESP_ERROR_CHECK(mcpwm_generator_set_force_level(d.generators[index], 0, true));
                    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
                        d.generators[index],
                        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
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
            phase_config.count_value = PEAK - NEUTRAL - SAMPLE_GUARD_TICKS;
            ESP_ERROR_CHECK(mcpwm_timer_set_phase_on_sync(sample_timer, &phase_config));
            ESP_ERROR_CHECK(mcpwm_timer_enable(sample_timer));
            ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
            ESP_ERROR_CHECK(esp_intr_alloc(i ? ETS_PWM1_INTR_SOURCE : ETS_PWM0_INTR_SOURCE,
                                           ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM, interrupt, (void *)i,
                                           nullptr));
        }
    }

    void start_timers()
    {
        for(auto &d : drive)
        {
            ESP_ERROR_CHECK(mcpwm_timer_start_stop(d.sample_timer, MCPWM_TIMER_START_NO_STOP));
            ESP_ERROR_CHECK(mcpwm_timer_start_stop(d.timer, MCPWM_TIMER_START_NO_STOP));
        }
        // 两组共享 PLL，仅在强制低电平期间按左轮计数器重装右轮。
        // 62 tick 补偿从读左计数到右组软件同步的实测时差，编译选项变化后需复测。
        auto level = portSET_INTERRUPT_MASK_FROM_ISR();
        unsigned pos = (phase(0) + 4000 + 62) % PERIOD;
        mcpwm_ll_timer_set_sync_phase_direction(
            &MCPWM1, 0, pos < PEAK ? MCPWM_TIMER_DIRECTION_UP : MCPWM_TIMER_DIRECTION_DOWN);
        mcpwm_ll_timer_set_sync_phase_value(&MCPWM1, 0, pos < PEAK ? pos : PERIOD - pos);
        mcpwm_ll_timer_trigger_soft_sync(&MCPWM1, 0);
        portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
        vTaskDelay(1);
        for(unsigned i = 0; i < 2; ++i)
        {
            mcpwm_ll_intr_clear_status(unit(i), ZERO | SAMPLE);
            mcpwm_ll_intr_enable(unit(i), ZERO | SAMPLE, true);
        }
    }
} // namespace pwm

namespace foc
{
    namespace
    {
        constexpr float TWO_PI = 6.28318530718f;
        constexpr float INV_SQRT3 = 0.57735026919f;
        struct pi_gains
        {
            float kp;
            float ki;
        };

        // 双组 10 kHz 下以原 400 Hz 整定为基准，实测选择 1.4 倍增益。
        constexpr pi_gains D_GAINS[2] = {{0.037023f, 146.37f}, {0.038313f, 151.5105f}};
        constexpr pi_gains Q_GAINS[2] = {{0.036975f, 146.20f}, {0.03735f, 148.57f}};
        // 一阶离散低通在每路 5 kHz 更新时的 -3 dB 频率为 1.8 kHz。
        constexpr float CURRENT_FILTER_RATE = 20389.584f;

        constexpr float BUS_LIMIT_RATIO = 0.48f;
        constexpr float POLE_PAIRS = 7.0f;
        constexpr uint32_t SINE_TABLE_SIZE = 512;
        constexpr uint32_t SINE_TABLE_MASK = SINE_TABLE_SIZE - 1;
        constexpr float MAX_TARGET_A = 6.0f;
        constexpr float OVERCURRENT_A = 6.0f;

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
        DRAM_ATTR float sine_table[SINE_TABLE_SIZE] = {};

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
                angle = fmodf(angle, TWO_PI);
            }
            else
            {
                angle -= static_cast<int32_t>(angle * (1.0f / TWO_PI)) * TWO_PI;
            }

            if(angle < 0.0f)
            {
                angle += TWO_PI;
            }

            return angle >= TWO_PI ? 0.0f : angle;
        }

        /**
         * @brief 通过正弦表和线性插值计算电角度的正弦、余弦
         *
         * @param[in] angle 已归一化的电角度，单位 rad，允许校准末端的 2π
         * @param[out] sn 电角度正弦
         * @param[out] cs 电角度余弦
         */
        void sincos(float angle, float &sn, float &cs)
        {
            const float position = angle * (SINE_TABLE_SIZE / TWO_PI);
            const uint32_t whole = static_cast<uint32_t>(position);
            const float fraction = position - static_cast<float>(whole);
            const uint32_t index = whole & SINE_TABLE_MASK;
            const uint32_t cosine = (index + SINE_TABLE_SIZE / 4) & SINE_TABLE_MASK;

            sn = sine_table[index] +
                 fraction * (sine_table[(index + 1) & SINE_TABLE_MASK] - sine_table[index]);
            cs = sine_table[cosine] +
                 fraction * (sine_table[(cosine + 1) & SINE_TABLE_MASK] - sine_table[cosine]);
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
            const float scale = 4000.0f / bus;
            uint32_t *duty[3] = {&out.duty_a, &out.duty_b, &out.duty_c};

            for(uint32_t i = 0; i < 3; ++i)
            {
                const float value = 2000.5f + (phase[i] + zero) * scale;
                const uint32_t count = static_cast<uint32_t>(value);
                *duty[i] = count < 320 ? 320 : (count > 3680 ? 3680 : count);
            }

            if(pwm::mode & 1)
            {
                const int high_ab = out.duty_a > out.duty_b ? out.duty_a : out.duty_b;
                const int low_ab = out.duty_a < out.duty_b ? out.duty_a : out.duty_b;
                const int room = (low_ab < int(out.duty_c) ? low_ab : int(out.duty_c)) - 320;
                // 将 A、B 最大值向 36% 靠拢，留出 2 us 边沿保护，最低相仍不少于 8%。
                const int cap =
                    timing::floor_ticks < 2080 ? int(timing::floor_ticks) - pwm::SAMPLE_GUARD_TICKS : 2320;
                const int need = high_ab - cap;
                if(need > 0)
                {
                    const auto shift = need < room ? need : room;
                    out.duty_a -= shift;
                    out.duty_b -= shift;
                    out.duty_c -= shift;
                }
            }
            return out;
        }
    } // namespace

#ifdef FOC_CHARACTERIZE
#include "bench_math.inc"
#endif
#ifdef FOC_BENCH
    void probe_wave(float turns, float &sn, float &cs)
    {
        sincos((turns - int(turns)) * TWO_PI, sn, cs);
    }
#endif

    /**
     * @brief 初始化内部 RAM 中的正弦查找表
     *
     * @note 在控制任务和 PWM 定时器启动前调用
     */
    void init()
    {
        for(uint32_t i = 0; i < SINE_TABLE_SIZE; ++i)
        {
            sine_table[i] = sinf(static_cast<float>(i) * (TWO_PI / SINE_TABLE_SIZE));
        }
    }

    /**
     * @brief 完成本次上电的电机方向和电角度零偏标定
     *
     * @param[in] index 电机索引
     * @param[in] direction 编码器方向，取 +1 或 -1
     * @param[in] mechanical_angle_rad 电角度为零时的机械角度
     */
    void set_alignment(uint32_t index, float direction, float mechanical_angle_rad)
    {
        motors[index].direction = direction;
        motors[index].zero_rad = wrap(direction * POLE_PAIRS * mechanical_angle_rad);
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
     * @param[in] target 期望 d/q 轴电流
     * @param[in] aligning 是否采用开环校准电压
     * @param[in] align_theta 校准电角度
     * @param[in] align_voltage 校准电压
     * @param[out] info 实际测量信息
     * @param[out] output PWM 命令
     *
     * @return true 成功生成命令
     * @return false 电流 PI 时间间隔或参数无效
     */
    bool update(uint32_t index, const pwm::sample &raw, const sensor::encoder_data &encoder,
                const motor::target_current &target, bool aligning, float align_theta, float align_voltage,
                motor::current_info &info, pwm::command &output)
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
            const float predicted_angle =
                encoder.single_turn_rad + encoder.speed_rad_s * (timing::prediction ? age * 1.0e-6f : 0.f);
            theta = wrap(motors[index].direction * POLE_PAIRS * predicted_angle - motors[index].zero_rad);
        }

        auto &state = motors[index];
        uint32_t dt_us = 100 * pwm::decimation;
        if(!aligning)
        {
            if(state.last_sample_us)
            {
                dt_us = raw.timestamp_us - state.last_sample_us;
            }
            state.last_sample_us = raw.timestamp_us;

            if(dt_us == 0 || dt_us > pwm::SAMPLE_TIMEOUT_US)
            {
                pwm::trip(motor::fault_code::SAMPLE_TIMEOUT, index, 0, 0, motor::fault_source::FOC_INTERVAL,
                          dt_us);
                return false;
            }
        }

        const float dt = dt_us * 1.0e-6f;
        const float filter_step = dt * CURRENT_FILTER_RATE;
        constexpr float nominal = 0.0001f * CURRENT_FILTER_RATE;
        const float filter_weight =
            dt_us == 100 ? nominal / (1.f + nominal) : filter_step / (1.f + filter_step);
        const float measured_a = adc::current(index * 2, raw.raw_a, index);
        const float measured_b = adc::current(index * 2 + 1, raw.raw_b, index);
        state.filtered_a += filter_weight * (measured_a - state.filtered_a);
        state.filtered_b += filter_weight * (measured_b - state.filtered_b);

        const float ia = state.filtered_a;
        const float ib = state.filtered_b;
        if(fabsf(ia) > OVERCURRENT_A || fabsf(ib) > OVERCURRENT_A)
        {
            pwm::trip(motor::fault_code::OVERCURRENT, index, raw.raw_a, raw.raw_b);
            return false;
        }

        const float ic = -ia - ib;
        const float beta = (ia + 2.0f * ib) * INV_SQRT3;
        float cs = 0.0f;
        float sn = 0.0f;
        sincos(theta, sn, cs);
        const float id = ia * cs + beta * sn;
        const float iq = beta * cs - ia * sn;

        info.timestamp_us = encoder.timestamp_us + int32_t(raw.timestamp_us - uint32_t(encoder.timestamp_us));
        info.electrical_angle_rad = theta;
        info.mechanical_angle_rad = encoder.angle_rad;
        info.mechanical_speed_rad_s = encoder.speed_rad_s;
        info.encoder_direction = aligning ? 0.0f : motors[index].direction;
        info.phase_A[0] = ia;
        info.phase_A[1] = ib;
        info.phase_A[2] = ic;
        info.id_A = id;
        info.iq_A = iq;
        info.valid = true;

        float vd = align_voltage;
        float vq = 0.0f;

        if(!aligning)
        {
            float target_d = target.id_A;
            float target_q = target.iq_A;
#ifdef FOC_BENCH
            const float raw_beta = (measured_a + 2.0f * measured_b) * INV_SQRT3;
            const float probe = current_probe::sample(
                index, raw.timestamp_us, measured_a * cs + raw_beta * sn, raw_beta * cs - measured_a * sn);
            target_d += (current_probe::axis == 0 ? probe : 0);
            target_q += (current_probe::axis == 1 ? probe : 0);
#endif
#if !defined(DIRECT_IQ) || defined(FOC_BENCH)
            const float disturbance = sensor::disturbance_current(index) * motors[index].direction;
            const auto &p = dob::params;
            // 只乘固定增益，沿用零目标立即撤销注入。持续补偿到零会留下可测驱动力。
            bool zero = target_q == 0.f;
#ifdef FOC_BENCH
            if(low::continuous)
                zero = false;
#endif
            const float compensation =
                zero ? 0.f : fmaxf(-p.limit_A, fminf(p.limit_A, -p.gain * disturbance));
            target_q += compensation;
            const float q_limit_squared = MAX_TARGET_A * MAX_TARGET_A - target_d * target_d;
            if(target_q * target_q > q_limit_squared)
                target_q = copysignf(sqrtf(fmaxf(0.0f, q_limit_squared)), target_q);
#endif
#ifdef FOC_BENCH
            auto &trace = low::rec[index];
            trace.dist = disturbance;
            trace.comp = compensation;
            trace.ref = target_q;
            current_probe::reference(index, target_d, target_q);
            const pi_gains d = {D_GAINS[index].kp * current_probe::d_scale[index],
                                D_GAINS[index].ki * current_probe::d_scale[index]};
            const pi_gains q = {Q_GAINS[index].kp * current_probe::q_scale[index],
                                Q_GAINS[index].ki * current_probe::q_scale[index]};
#else
            constexpr float gain = 1.4f;
            const pi_gains d{D_GAINS[index].kp * gain, D_GAINS[index].ki * gain};
            const pi_gains q{Q_GAINS[index].kp * gain, Q_GAINS[index].ki * gain};
#endif
            const float error_d = target_d - id;
            const float error_q = target_q - iq;
            const float proportional_d = d.kp * error_d;
            const float proportional_q = q.kp * error_q;
            const float candidate_d = motors[index].integral_d + d.ki * dt * error_d;
            const float candidate_q = motors[index].integral_q + q.ki * dt * error_q;

            vd = proportional_d + candidate_d;
            vq = proportional_q + candidate_q;
            const float limit = BUS_LIMIT_RATIO * bus;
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

#ifdef FOC_BENCH
        if(!aligning && timing::prediction == 2)
            sincos(wrap(theta + motors[index].direction * POLE_PAIRS * encoder.speed_rad_s *
                                    ((pwm::PERIOD - raw.a_start) / 80 + 50 * pwm::decimation) * 1.e-6f),
                   sn, cs);
#endif
        output = modulation(vd, vq, cs, sn, bus);

        output.sample_us = raw.timestamp_us;
#ifdef FOC_BENCH
        if(!aligning)
        {
            output.command_seq = low::rec[index].seq;
            low::direction[index] = int(info.encoder_direction) * (index ? 1 : -1);
            auto &r = low::rec[index];
            r.vd = vd;
            r.vq = vq;
            if(low::active == 3)
                low::response(index, raw.timestamp_us, info.iq_A);
        }
#endif
        return true;
    }
} // namespace foc

namespace motor
{
    namespace
    {
        constexpr uint32_t ENCODER_TIMEOUT_US = 1500;
        constexpr uint32_t WAIT_TIMEOUT_US = 10000000;
        constexpr uint32_t ALIGN_GAP_US = 2000000;
        constexpr uint32_t ALIGN_LOCK_US = 200000;
        constexpr uint32_t ALIGN_LOCK_TIMEOUT_US = 600000;
        constexpr uint32_t ALIGN_SWEEP_US = 2400000;
        constexpr uint32_t ALIGN_SETTLE_US = 100000;
        constexpr uint32_t ALIGN_FINAL_US = 400000;
        constexpr uint32_t ALIGN_FINAL_TIMEOUT_US = 700000;
        constexpr float ALIGN_VOLTAGE = 0.24f;
        constexpr float ALIGN_MIN_DELTA = 1.2f;
        constexpr float ALIGN_MAX_DELTA = 2.3f;
        constexpr float ALIGN_MAX_SPEED = 0.5f;
        constexpr float TWO_PI = 6.28318530718f;
        constexpr float MAX_TARGET_A = foc::MAX_TARGET_A;

        enum class stage : uint8_t
        {
            WAITING,
            LOCK,
            SWEEP,
            UNWIND,
            FINAL,
            STOP,
            RUN
        };

        struct session
        {
            stage state = stage::WAITING;
            uint8_t motor = 0;
            uint64_t began_us = 0;
            uint32_t boot_us = 0;
            uint32_t seen_sequence[2] = {};
            uint64_t seen_encoder_us[2] = {};
            float start_angle = 0.0f;
            double final_angle_sum = 0.0;
            uint16_t stable_count = 0;
            uint16_t final_count = 0;
            float home_rad[2] = {};
            float peak_rad[2] = {};
        };

        session calibration{};
        foc_info latest{};
        portMUX_TYPE info_lock = portMUX_INITIALIZER_UNLOCKED;
        uint32_t initialized = 0;
        uint32_t task_ready = 0;
        uint32_t sensor_ok = 0;
        uint32_t ready = 0;

        constexpr uint32_t CONTROL_TIMEOUT_US = 20000;

        uint32_t command_time_us = 0;
        uint32_t command_watchdog_enabled = 0;

        /**
         * @brief 获取当前 32 位微秒时间
         *
         * @return 当前计数
         */
        uint32_t now32()
        {
            return static_cast<uint32_t>(esp_timer_get_time());
        }

        /**
         * @brief 进入某台电机的开环锁定校准
         *
         * @param[in] index 电机索引
         * @param[in] now64 当前 64 位微秒时间
         */
        void begin_alignment(uint8_t index, uint64_t now64)
        {
            calibration.motor = index;
            calibration.state = stage::LOCK;
            calibration.began_us = now64;
            calibration.stable_count = 0;
            calibration.final_count = 0;
            calibration.final_angle_sum = 0.0;

            if(!pwm::start(1U << index))
            {
                pwm::trip(fault_code::ALIGNMENT, index);
            }
        }

        /**
         * @brief 按最新状态公开测得的电流数据
         *
         * @param[in] index 电机索引
         * @param[in] current 反馈数据
         */
        void publish_current(uint32_t index, const current_info &current)
        {
            portENTER_CRITICAL(&info_lock);
            latest.current[index] = current;
            portEXIT_CRITICAL(&info_lock);
        }

        /**
         * @brief 获取目标电流快照
         *
         * @param[in] index 电机索引
         *
         * @return 目标电流
         */
        target_current get_target(uint32_t index)
        {
            portENTER_CRITICAL(&info_lock);
            const target_current value = latest.target[index];
#ifdef FOC_BENCH
            low::rec[index].seq = latest.command_sequence;
            low::accept(index, latest.command_sequence, value.iq_A);
#endif
            portEXIT_CRITICAL(&info_lock);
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
        bool fresh(const sensor::encoder_data &encoder, uint64_t now64)
        {
            return encoder.timestamp_us != 0 && now64 >= encoder.timestamp_us &&
                   now64 - encoder.timestamp_us <= ENCODER_TIMEOUT_US;
        }

        /**
         * @brief 推进开机方向辨识与零偏校准状态机
         *
         * @param[in] sensors 最新编码器快照
         * @param[in] now 当前 32 位微秒时间
         * @param[in] now64 当前 64 位微秒时间
         */
        void calibrate(const sensor::package &sensors, uint32_t now, uint64_t now64)
        {
            const sensor::encoder_data encoders[2] = {sensors.left_encoder, sensors.right_encoder};

            if(calibration.state == stage::WAITING)
            {
                uint16_t bus_raw = 0;
                uint32_t bus_us = 0;
                pwm::get_bus(bus_raw, bus_us);

                const bool bus_valid =
                    bus_us != 0 && now32() - bus_us <= pwm::BUS_TIMEOUT_US && adc::valid_bus(bus_raw);

                if(bus_valid && sensors.imu.timestamp_us != 0 && fresh(encoders[0], now64) &&
                   fresh(encoders[1], now64))
                {
                    calibration.home_rad[0] = encoders[0].angle_rad;
                    calibration.home_rad[1] = encoders[1].angle_rad;
                    begin_alignment(0, now64);
                }
                else if(now - calibration.boot_us > WAIT_TIMEOUT_US)
                {
                    pwm::trip(bus_valid ? fault_code::SENSOR_TIMEOUT : fault_code::BUS_VOLTAGE);
                }
                return;
            }

            const float offset[2] = {encoders[0].angle_rad - calibration.home_rad[0],
                                     encoders[1].angle_rad - calibration.home_rad[1]};
            for(uint32_t i = 0; i < 2; ++i)
            {
                calibration.peak_rad[i] = fmaxf(calibration.peak_rad[i], fabsf(offset[i]));
            }

            if(calibration.state == stage::STOP)
            {
                if(pwm::is_running() || pwm::is_requested())
                {
                    return;
                }

                if(calibration.motor == 0)
                {
                    if(now64 - calibration.began_us < ALIGN_GAP_US)
                    {
                        return;
                    }

                    begin_alignment(1, now64);
                }
                else
                {
                    foc::reset();
                    calibration.state = stage::RUN;
                    calibration.began_us = now64;

                    portENTER_CRITICAL(&info_lock);
                    for(uint32_t i = 0; i < 2; ++i)
                    {
                        latest.alignment_error_rad[i] = offset[i];
                        latest.alignment_peak_rad[i] = calibration.peak_rad[i];
                    }
                    portEXIT_CRITICAL(&info_lock);

                    if(!pwm::start(3U))
                    {
                        pwm::trip(fault_code::ALIGNMENT);
                    }
                }
                return;
            }

            const uint8_t index = calibration.motor;
            const sensor::encoder_data &encoder = encoders[index];

            if(!fresh(encoder, now64))
            {
                pwm::trip(fault_code::SENSOR_TIMEOUT, index, 0, 0, fault_source::ENCODER_AGE,
                          static_cast<uint32_t>(now64 - encoder.timestamp_us));
                return;
            }

            const bool updated = encoder.timestamp_us != calibration.seen_encoder_us[index];
            if(updated)
            {
                calibration.seen_encoder_us[index] = encoder.timestamp_us;
            }

            const uint64_t elapsed = now64 - calibration.began_us;

            if(calibration.state == stage::LOCK)
            {
                if(updated && elapsed >= ALIGN_SETTLE_US)
                {
                    calibration.stable_count =
                        fabsf(encoder.speed_rad_s) < ALIGN_MAX_SPEED ? calibration.stable_count + 1U : 0U;
                }

                if(elapsed >= ALIGN_LOCK_US && calibration.stable_count >= 10)
                {
                    calibration.start_angle = encoder.angle_rad;
                    calibration.state = stage::SWEEP;
                    calibration.began_us = now64;
                }
                else if(elapsed > ALIGN_LOCK_TIMEOUT_US)
                {
                    pwm::trip(fault_code::ALIGNMENT, index, 0, 0, fault_source::NONE, elapsed);
                }
            }
            else if(calibration.state == stage::SWEEP && elapsed >= ALIGN_SWEEP_US)
            {
                const float delta = encoder.angle_rad - calibration.start_angle;

                if(fabsf(delta) < ALIGN_MIN_DELTA || fabsf(delta) > ALIGN_MAX_DELTA)
                {
                    pwm::trip(fault_code::ALIGNMENT, index, 0, 0, fault_source::NONE, elapsed);
                }
                else
                {
                    calibration.start_angle = delta > 0.0f ? 1.0f : -1.0f;
                    calibration.state = stage::UNWIND;
                    calibration.began_us = now64;
                }
            }
            else if(calibration.state == stage::UNWIND && elapsed >= ALIGN_SWEEP_US)
            {
                calibration.state = stage::FINAL;
                calibration.began_us = now64;
            }
            else if(calibration.state == stage::FINAL)
            {
                if(updated && elapsed >= ALIGN_SETTLE_US)
                {
                    if(fabsf(encoder.speed_rad_s) < ALIGN_MAX_SPEED)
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

                if(elapsed >= ALIGN_FINAL_US && calibration.final_count >= 10)
                {
                    const float final_angle =
                        static_cast<float>(calibration.final_angle_sum / calibration.final_count);
                    foc::set_alignment(index, calibration.start_angle, final_angle);
                    pwm::stop();
                    calibration.state = stage::STOP;
                    calibration.began_us = now64;
                }
                else if(elapsed > ALIGN_FINAL_TIMEOUT_US)
                {
                    pwm::trip(fault_code::ALIGNMENT, index, 0, 0, fault_source::NONE, elapsed);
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
        void process_sample(uint32_t index, const pwm::sample &sample, const sensor::encoder_data &encoder)
        {
            if(!pwm::is_running() || (sample.flags & 63U) != 63U)
            {
                return;
            }

            if(now32() - sample.timestamp_us > pwm::SAMPLE_TIMEOUT_US)
            {
                pwm::trip(fault_code::SAMPLE_TIMEOUT, index, 0, 0, fault_source::FOC_SAMPLE,
                          now32() - sample.timestamp_us);
                return;
            }

            uint16_t bus_raw = 0;
            uint32_t bus_stamp = 0;
            pwm::get_bus(bus_raw, bus_stamp);

            if(bus_stamp == 0 || now32() - bus_stamp > pwm::BUS_TIMEOUT_US)
            {
                pwm::trip(fault_code::BUS_STALE);
                return;
            }

            if(!adc::valid_bus(sample.raw_bus))
            {
                pwm::trip(fault_code::BUS_VOLTAGE);
                return;
            }

            const bool aligning = calibration.state == stage::LOCK || calibration.state == stage::SWEEP ||
                                  calibration.state == stage::UNWIND || calibration.state == stage::FINAL;

            if(aligning && index != calibration.motor)
            {
                return;
            }

            if(!aligning && calibration.state != stage::RUN)
            {
                return;
            }

            float theta = 0.0f;
            float voltage = 0.0f;

            if(aligning)
            {
                const uint32_t elapsed = sample.timestamp_us - static_cast<uint32_t>(calibration.began_us);

                if(calibration.state == stage::SWEEP || calibration.state == stage::UNWIND)
                {
                    const float progress = fminf(static_cast<float>(elapsed) / ALIGN_SWEEP_US, 1.0f);
                    const float rotation = calibration.state == stage::SWEEP ? progress : 1.0f - progress;
                    theta = 2.0f * TWO_PI * rotation;
                    voltage = ALIGN_VOLTAGE;
                }
                else if(calibration.state == stage::LOCK)
                {
                    voltage = ALIGN_VOLTAGE * fminf(static_cast<float>(elapsed) / 50000.0f, 1.0f);
                }
                else
                {
                    voltage = ALIGN_VOLTAGE;
                }
            }

            current_info current{};
            pwm::command output{};

            auto target = get_target(index);
#ifdef FOC_BENCH
            const auto dt = sample.timestamp_us - __atomic_load_n(&timing::step, __ATOMIC_ACQUIRE);
            if(timing::step && dt < 25000)
                target.iq_A = (index ? 1.f : -1.f) * (dt < 4000    ? 0.f
                                                      : dt < 12000 ? .5f
                                                      : dt < 20000 ? -.5f
                                                                   : 0.f);
            const bool measuring = timing::measuring();
            auto math_start = measuring ? esp_cpu_get_cycle_count() : 0;
#endif
            if(!foc::update(index, sample, encoder, target, aligning, theta, voltage, current, output))
            {
                pwm::trip(fault_code::SAMPLE_TIMEOUT, index, 0, 0, fault_source::FOC_REJECT);
                return;
            }

#ifdef FOC_BENCH
            unsigned math_cycles = measuring ? esp_cpu_get_cycle_count() - math_start : 0;
#endif
            pwm::set_command(index, output);
#ifdef FOC_BENCH
            if(measuring)
                timing::record(timing::MATH, math_cycles / 24);
            // 串行化采集点放在提交之后，不占用三相写入的时隙。
            if(!aligning && low::active)
                low::sample(index, sample, encoder, current, target.iq_A, low::rec[index].vd,
                            low::rec[index].vq);
            if(measuring && !aligning)
            {
                unsigned prev = timing::sample_gap[index];
                if(prev && sample.timestamp_us - prev > timing::max_gap[index])
                    timing::max_gap[index] = sample.timestamp_us - prev;
                timing::sample_gap[index] = sample.timestamp_us;
                auto &v = timing::sig[index];
                ++v.n;
                v.id2 += current.id_A * current.id_A;
                v.iq2 += current.iq_A * current.iq_A;
                v.iq_sum += current.iq_A;
                const auto err = current.iq_A - target.iq_A;
                if(timing::step && dt < 25000 && timing::captured[index] < 300)
                {
                    auto &v = timing::points[index][timing::captured[index]++];
                    v = {dt, target.iq_A, current.id_A, current.iq_A, current.mechanical_speed_rad_s};
                }
                v.err2 += err * err;
                if(fabsf(current.iq_A) > v.peak)
                    v.peak = fabsf(current.iq_A);
                if(fabsf(current.mechanical_speed_rad_s) > v.velocity)
                    v.velocity = fabsf(current.mechanical_speed_rad_s);
                if(output.duty_a < v.min_duty)
                    v.min_duty = output.duty_a;
                if(output.duty_a > v.max_duty)
                    v.max_duty = output.duty_a;
                if(pwm::reverse(output))
                    ++v.changed;
                const unsigned cap =
                    timing::floor_ticks < 2080 ? timing::floor_ticks - pwm::SAMPLE_GUARD_TICKS : 2320;
                if(output.duty_a == 320 || output.duty_b == 320 || output.duty_c == 320 ||
                   (pwm::mode & 1 && (output.duty_a == cap || output.duty_b == cap)))
                    ++v.shift;
            }
#endif
            if(!aligning)
            {
                sensor::set_motor_current(index, current.encoder_direction * current.iq_A);
#ifdef FOC_BENCH
                low::rec[index].last_iq = sample.timestamp_us;
#endif
            }
            publish_current(index, current);
        }

        /**
         * @brief 唯一的 Sensor 与双电机 FOC 控制任务
         *
         * @param[in] arg 未使用
         */
        void task(void *)
        {
            // 固定硬件的 PVCC 门控；PWM 在初始化期间保持强制低电平
            pwm::init();
            ESP_ERROR_CHECK(gpio_set_direction(GPIO_NUM_7, GPIO_MODE_OUTPUT));
            ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_7, 1));
            vTaskDelay(pdMS_TO_TICKS(10));

            adc::init();
            foc::init();
#ifdef FOC_CHARACTERIZE
            printf("INFO freq=%d/%d fast_src=%d\n", esp_clk_cpu_freq(), esp_clk_apb_freq(),
                   int(REG_GET_FIELD(RTC_CNTL_CLK_CONF_REG, RTC_CNTL_FAST_CLK_RTC_SEL)));
            adc::scan();
            foc::compare_math<4096, 0>();
            foc::compare_math<512, 0>();
            foc::compare_math<256, 0>();
            foc::compare_math<1024, 1>();
            foc::compare_math<512, 2>();
            foc::compare_math<512, 3>();
#endif

            const bool ok = sensor::init();
            if(ok)
                pwm::start_timers();
            __atomic_store_n(&sensor_ok, ok ? 1U : 0U, __ATOMIC_RELEASE);
            __atomic_store_n(&task_ready, 1U, __ATOMIC_RELEASE);

            if(!ok)
            {
                pwm::trip(fault_code::SENSOR_INIT);
                vTaskDelete(nullptr);
                return;
            }

            calibration.began_us = esp_timer_get_time();
            calibration.boot_us = static_cast<uint32_t>(calibration.began_us);

            while(true)
            {

#ifdef FOC_BENCH
                if(__atomic_load_n(&low::setting, __ATOMIC_ACQUIRE))
                {
                    dob::params = low::next;
                    __atomic_store_n(&low::setting, 0U, __ATOMIC_RELEASE);
                }
#endif
                const bool running = calibration.state == stage::RUN;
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

                    if(pwm::get_fault_code() == fault_code::NONE)
                    {
                        const uint64_t now = esp_timer_get_time();
                        calibrate(sensors, static_cast<uint32_t>(now), now);
                    }
                }

                const uint64_t now64 = esp_timer_get_time();
                const uint32_t now = static_cast<uint32_t>(now64);
                pwm::heartbeat(now);

                if(running && pwm::is_requested() && pwm::get_fault_code() == fault_code::NONE)
                {
                    const uint32_t active = __atomic_load_n(&pwm::mask, __ATOMIC_ACQUIRE);
                    for(uint32_t index = 0; index < 2; ++index)
                    {
                        if((active & (1U << index)) && !fresh(encoders[index], now64))
                        {
                            pwm::trip(fault_code::SENSOR_TIMEOUT, index, 0, 0, fault_source::ENCODER_AGE,
                                      static_cast<uint32_t>(now64 - encoders[index].timestamp_us));
                            break;
                        }
                    }
                }

                if(calibration.state == stage::RUN && pwm::get_fault_code() == fault_code::NONE &&
                   __atomic_load_n(&command_watchdog_enabled, __ATOMIC_ACQUIRE) != 0)
                {
                    const auto stamp = __atomic_load_n(&command_time_us, __ATOMIC_ACQUIRE);
                    if(int32_t(now - stamp) > int32_t(CONTROL_TIMEOUT_US))
                    {
                        pwm::trip(fault_code::COMMAND_TIMEOUT);
                    }
                }

                for(uint32_t index = 0; index < 2; ++index)
                {
                    pwm::sample sample{};
                    if(!pwm::get_sample(index, calibration.seen_sequence[index], sample))
                    {
                        continue;
                    }

                    if(timing::measuring() && running)
                        timing::wheel[index].skipped +=
                            sample.sequence - calibration.seen_sequence[index] - 1;
                    calibration.seen_sequence[index] = sample.sequence;

#ifdef FOC_BENCH
                    if(low::scan_count && low::scan[index] < low::scan_count)
                    {
                        // 仅在 ABORT 后且所有输出已强制为低时访问。定时器及 ADC 仍真实运行。
                        unsigned n = low::scan[index];
                        auto &d = pwm::drive[index];
                        if(n || d.applied.sample_us == 1001)
                        {
                            auto &row =
                                reinterpret_cast<low::Window *>(low::memory)[index * low::scan_count + n];
                            row = {sample.timestamp_us,
                                   uint16_t(sample.sequence),
                                   uint16_t(n ? d.applied.sample_us : 1),
                                   uint16_t(sample.duty_a),
                                   uint16_t(sample.duty_b),
                                   uint16_t(d.planned),
                                   uint16_t(sample.a_start),
                                   uint16_t(sample.a_end),
                                   uint16_t(sample.b_end)};
                            ++n;
                        }
                        float sn, cs;
                        foc::probe_wave((n % 720) / 720.f, sn, cs);
                        auto cmd = foc::modulation(low::magnitude, 0, cs, sn, 1);
                        cmd.sample_us = n ? n % 720 + 1 : 1001;
                        pwm::set_command(index, cmd);
                        __atomic_store_n(&low::scan[index], n, __ATOMIC_RELEASE);
                    }
#endif
                    if(!(sample.flags & 1U) || !pwm::is_running())
                    {
                        continue;
                    }

                    const uint64_t sample_now_us = esp_timer_get_time();
                    const uint32_t sample_age_us = static_cast<uint32_t>(sample_now_us) - sample.timestamp_us;

                    if(pwm::get_fault_code() != fault_code::NONE || sample_now_us < sample_age_us ||
                       sample_now_us - sample_age_us < calibration.began_us)
                    {
                        continue;
                    }

                    const sensor::encoder_data &encoder = encoders[index];

                    if(!fresh(encoder, now64))
                    {
                        pwm::trip(fault_code::SENSOR_TIMEOUT, index, 0, 0, fault_source::ENCODER_AGE,
                                  static_cast<uint32_t>(now64 - encoder.timestamp_us));
                        break;
                    }

#ifdef FOC_BENCH
                    const uint32_t compute_start = esp_timer_get_time();
                    timing::record(timing::AGE_L + index, compute_start - encoder.timestamp_us);
                    const int wait =
                        compute_start - sample.timestamp_us - (sample.b_end - sample.a_start) / 80;
                    timing::record(timing::POST_L + index, wait > 0 ? wait : 0);
                    timing::record(timing::WAIT_L + index, compute_start - sample.timestamp_us);
                    const bool measure = timing::measuring();
                    auto start = measure ? timing::task_clock() : esp_cpu_get_cycle_count();
#endif
                    process_sample(index, sample, encoder);
#ifdef FOC_BENCH
                    const unsigned cycles =
                        (measure ? timing::task_clock() : esp_cpu_get_cycle_count()) - start;
                    if(measure)
                        timing::foc_cycles += cycles;
                    if(timing::profile && running)
                    {
                        auto &m = timing::production[index];
                        m.cycles += cycles;
                        ++m.n;
                        if(cycles > m.worst)
                            m.worst = cycles;
                    }
                    timing::record(timing::EXEC_L + index, uint32_t(esp_timer_get_time()) - compute_start);
#endif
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
                        continue;
                    const bool measure = timing::measuring();
                    auto start = measure ? timing::task_clock() : 0;
                    if(measure)
                        timing::handled = false;
                    sensor::poll(!pwm::is_requested());
                    if(measure)
                    {
                        ++timing::loops;
                        auto cost = timing::task_clock() - start;
                        timing::poll_cycles += cost;
                        if(timing::handled)
                            timing::active_poll += cost;
                    }
                }

                if(calibration.state == stage::RUN && pwm::is_running() &&
                   pwm::get_fault_code() == fault_code::NONE)
                {
                    __atomic_store_n(&ready, 1U, __ATOMIC_RELEASE);
                }

                if(pwm::get_fault_code() != fault_code::NONE)
                {
                    __atomic_store_n(&ready, 0U, __ATOMIC_RELEASE);
                }
            }
        }
    } // namespace

    /**
     * @brief 初始化电机硬件并启动自动校准任务
     *
     * @return true 初始化成功
     * @return false 传感器任务初始化失败
     */
    bool init()
    {
        if(__atomic_load_n(&initialized, __ATOMIC_ACQUIRE))
        {
            return true;
        }

        if(xTaskCreatePinnedToCore(task, "motor_control", 5120, nullptr, 5, nullptr, 1) != pdPASS)
        {
            gpio_set_level(GPIO_NUM_7, 0);
            return false;
        }

        while(!__atomic_load_n(&task_ready, __ATOMIC_ACQUIRE))
        {
            vTaskDelay(1);
        }

        if(!__atomic_load_n(&sensor_ok, __ATOMIC_ACQUIRE))
        {
            gpio_set_level(GPIO_NUM_7, 0);
            return false;
        }

        __atomic_store_n(&initialized, 1U, __ATOMIC_RELEASE);
        return true;
    }

    // 车体前进方向为正。两个目标和命令时间作为同一笔更新交给控制任务。
    bool set_iq(float left_A, float right_A)
    {
        if(!isfinite(left_A) || !isfinite(right_A) || fabsf(left_A) > MAX_TARGET_A ||
           fabsf(right_A) > MAX_TARGET_A || !__atomic_load_n(&ready, __ATOMIC_ACQUIRE) ||
           pwm::get_fault_code() != fault_code::NONE)
            return false;
        portENTER_CRITICAL(&info_lock);
        latest.target[0] = {0, -left_A};
        latest.target[1] = {0, right_A};
        latest.command_us = esp_timer_get_time();
        ++latest.command_sequence;
#ifdef FOC_BENCH
        if(low::active == 3)
        {
            auto *p = low::path(latest.command_sequence);
            if(p)
            {
                p->issued = latest.command_us;
                p->seq = latest.command_sequence;
            }
        }
#endif
        __atomic_store_n(&command_time_us, uint32_t(latest.command_us), __ATOMIC_RELEASE);
        __atomic_store_n(&command_watchdog_enabled, 1U, __ATOMIC_RELEASE);
        portEXIT_CRITICAL(&info_lock);
        return true;
    }

    void release_iq()
    {
        portENTER_CRITICAL(&info_lock);
        latest.target[0] = latest.target[1] = {};
        latest.command_us = 0;
        __atomic_store_n(&command_watchdog_enabled, 0U, __ATOMIC_RELEASE);
        portEXIT_CRITICAL(&info_lock);
    }

    /**
     * @brief 锁存平衡控制故障并立即关闭全部 PWM 输出
     *
     * @note 故障锁存后需要重启系统才能重新运行电机
     */
    void emergency_stop()
    {
        pwm::trip(fault_code::EMERGENCY_STOP);
    }

    // 仅响应控制台查询，在同一段短临界区内用左、右、左读数消除读序偏差。
    int phase_error_ticks()
    {
        const auto level = portSET_INTERRUPT_MASK_FROM_ISR();
        const unsigned a = pwm::phase(0), b = pwm::phase(1), c = pwm::phase(0);
        portCLEAR_INTERRUPT_MASK_FROM_ISR(level);
        const unsigned mid = a + (c + pwm::PERIOD - a) % pwm::PERIOD / 2;
        return int((b + 2 * pwm::PERIOD - mid) % pwm::PERIOD) - int(pwm::PEAK);
    }

    // 读回两组发生器的连续强制位，仅用于串口确认关断。
    bool outputs_forced_low()
    {
        for(unsigned i = 0; i < 2; ++i)
        {
            for(unsigned op = 0; op < 2; ++op)
            {
                mcpwm_gen_force_reg_t force{};
                force.val = pwm::unit(i)->operators[op].gen_force.val;
                if(force.gen_cntuforce_upmethod != 0 || force.gen_a_cntuforce_mode != 1 ||
                   (!op && force.gen_b_cntuforce_mode != 1))
                    return false;
            }
        }
        return true;
    }

    /**
     * @brief 返回当前目标、测量值、母线电压和故障快照
     *
     * @param[out] snapshot 状态快照
     *
     * @return true 模块已初始化
     */
    bool get_info(foc_info &snapshot)
    {
        if(!__atomic_load_n(&initialized, __ATOMIC_ACQUIRE))
        {
            snapshot = foc_info{};
            return false;
        }

        portENTER_CRITICAL(&info_lock);
        snapshot = latest;
        portEXIT_CRITICAL(&info_lock);

        snapshot.initialized = true;
        snapshot.fault = pwm::get_fault();
        snapshot.ready =
            __atomic_load_n(&ready, __ATOMIC_ACQUIRE) != 0 && snapshot.fault.code == fault_code::NONE;

        uint16_t bus_raw = 0;
        uint32_t bus_us = 0;
        pwm::get_bus(bus_raw, bus_us);
        const uint64_t now = static_cast<uint64_t>(esp_timer_get_time());
        const uint32_t age = static_cast<uint32_t>(now) - bus_us;

        if(bus_us != 0 && age <= pwm::BUS_TIMEOUT_US)
        {
            snapshot.bus_voltage_V = adc::voltage(bus_raw);
            snapshot.bus_timestamp_us = now >= age ? now - age : 0;
        }

        return true;
    }
} // namespace motor

#ifdef FOC_BENCH
// 离线测量固件，用户命令触发。只允许在六路已强制拉低的锁存停机态运行。
bool low::offline(const char *line)
{
    if(!motor::outputs_forced_low() || pwm::get_fault_code() != motor::fault_code::EMERGENCY_STOP)
    {
        puts("REJECTED");
        return true;
    }
    unsigned old, div, cycle, order;
    free(memory);
    memory = nullptr;
    rec[0].n = rec[1].n = 0;
    if(sscanf(line, "MAP %f %u", &magnitude, &old) == 2)
    {
        kind = 5;
        constexpr unsigned n = 2160;
        capacity = n * 2 * sizeof(Window);
        memory = static_cast<uint8_t *>(calloc(1, capacity));
        if(!memory)
        {
            puts("ALLOC_FAIL");
            return true;
        }
        scan[0] = scan[1] = 0;
        old_window = old;
        __atomic_store_n(&scan_count, n, __ATOMIC_RELEASE);
        while(__atomic_load_n(&scan[0], __ATOMIC_ACQUIRE) < n ||
              __atomic_load_n(&scan[1], __ATOMIC_ACQUIRE) < n)
            vTaskDelay(1);
        __atomic_store_n(&scan_count, 0U, __ATOMIC_RELEASE);
        old_window = false;
    }
    else if(sscanf(line, "STATIC %u %u %u", &div, &cycle, &order) == 3 && div <= 1 && cycle >= 1 &&
            cycle <= 5)
    {
        kind = 6;
        constexpr int n = 4608;
        capacity = n * 10 * sizeof(uint16_t);
        memory = static_cast<uint8_t *>(calloc(1, capacity));
        if(!memory)
        {
            puts("ALLOC_FAIL");
            return true;
        }
        __atomic_store_n(&raw_scan, true, __ATOMIC_RELEASE);
        vTaskDelay(2);
        adc_ll_set_sar_clk_div(ADC_UNIT_1, div);
        adc_ll_set_sample_cycle(cycle);
        auto dst = reinterpret_cast<uint16_t *>(memory);
        unsigned errors = 0;
        for(int i = 0; i < n; ++i)
            for(unsigned j = 0; j < 5; ++j)
            {
                // 每路读两次，分别对照正序、倒序、母线在左 B 前三种扫描次序。
                const unsigned map[] = {0, 4, 1, 2, 3};
                const unsigned ch = order == 0 ? j : order == 1 ? 4 - j : map[j];
                for(int r = 0; r < 2; ++r)
                    if(!adc::read(adc::CHANNEL[ch], dst[i * 10 + ch * 2 + r]))
                        ++errors;
            }
        adc_ll_set_sar_clk_div(ADC_UNIT_1, 0);
        adc_ll_set_sample_cycle(2);
        __atomic_store_n(&raw_scan, false, __ATOMIC_RELEASE);
        printf("ADC errors=%u\n", errors);
    }
    else
    {
        puts("REJECTED");
        return true;
    }
    puts("END offline");
    return true;
}
#endif
