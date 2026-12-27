#include "sensor.h"

#include "dob.h"

#include "board.h"

#include "esp_timer.h"
#include <math.h>

#include "driver/i2c_master.h"
#include "driver/gptimer.h"
#include "hal/i2c_ll.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace
{
    namespace i2c
    {
        struct context
        {
            i2c_master_bus_handle_t bus = nullptr;
            i2c_master_dev_handle_t dev = nullptr;

            uint64_t completion_time_us = 0;
            uint64_t submitted_us = 0;
            bool pending = false;
            i2c_dev_t* hw;
            uint8_t* rx;
            uint32_t length;
            bool encoder_pointer = false;
            uint8_t address = board::encoder_address;
        };

        context left;
        context right;

        void init_bus(context& ctx, i2c_port_num_t port, gpio_num_t sda, gpio_num_t scl, uint32_t frequency)
        {
            ctx.encoder_pointer = false;
            ctx.address = board::encoder_address;

            i2c_master_bus_config_t bus_config{};
            bus_config.i2c_port = port;
            bus_config.sda_io_num = sda;
            bus_config.scl_io_num = scl;
            bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
            bus_config.glitch_ignore_cnt = 7;
            ctx.hw = I2C_LL_GET_HW(port);

            ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &ctx.bus));

            i2c_device_config_t dev_config{};
            dev_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
            dev_config.device_address = board::encoder_address;
            dev_config.scl_speed_hz = frequency;

            ESP_ERROR_CHECK(i2c_master_bus_add_device(ctx.bus, &dev_config, &ctx.dev));
        }

        /**
         * @brief 初始化传感器 I2C
         */
        void init()
        {
            init_bus(left, board::left_port, board::left_sda, board::left_scl, board::i2c_hz);

            init_bus(right, board::right_port, board::right_sda, board::right_scl, board::i2c_hz);
        }

        /**
         * @brief 重建 I2C 总线及设备
         *
         * @param[in, out] ctx I2C 上下文
         *
         * @note 仅允许在所有者任务中调用
         */
        void rebuild(context& ctx)
        {
            ESP_ERROR_CHECK(i2c_master_bus_reset(ctx.bus));
            ctx.encoder_pointer = false;
            ctx.address = board::encoder_address;
        }

        /**
         * @brief 修改右侧 I2C 设备地址
         *
         * @param[in] address 设备地址
         */
        void set_right_address(uint8_t address)
        {
            ESP_ERROR_CHECK(i2c_master_device_change_address(right.dev, address, -1));
            right.address = address;
        }

        /**
         * @brief 发起传感器 I2C 异步读取
         *
         * @param[in, out] ctx 左侧或右侧总线上下文
         * @param[in] reg 寄存器地址
         * @param[out] data 接收缓冲区
         * @param[in] size 读取长度
         */
        void read(context& ctx, const uint8_t* reg, uint8_t* data, size_t size)
        {
            // 最长 7 条命令、14 字节，一次填完硬件命令表及 FIFO。
            auto* hw = ctx.hw;
            ctx.pending = true;
            ctx.rx = data;
            ctx.length = size;
            const bool encoder = ctx.address == board::encoder_address;
            // AS5600 连读 RAW_ANGLE 保留寄存器指针，省去重复写地址。
            const bool retained = encoder && ctx.encoder_pointer;
            if(encoder)
            {
                ctx.encoder_pointer = *reg == 0x0C;
            }
            i2c_ll_disable_intr_mask(hw, I2C_LL_INTR_MASK);
            i2c_ll_clear_intr_mask(hw, I2C_LL_INTR_MASK);
            i2c_ll_txfifo_rst(hw);
            i2c_ll_rxfifo_rst(hw);
            int32_t pos = 0;
            auto command = [&](uint32_t op, uint32_t bytes = 0, bool nack = false)
            {
                i2c_ll_hw_cmd_t cmd{};
                cmd.op_code = op;
                cmd.byte_num = bytes;
                cmd.ack_en = op == I2C_LL_CMD_WRITE;
                cmd.ack_val = nack;
                i2c_ll_master_write_cmd_reg(hw, cmd, pos++);
            };
            const auto addr = uint8_t(ctx.address << 1);
            const uint8_t tx[] = {addr, *reg, uint8_t(addr | 1)};
            if(!retained)
            {
                command(I2C_LL_CMD_RESTART);
                command(I2C_LL_CMD_WRITE, 2);
            }
            i2c_ll_write_txfifo(hw, tx + (retained ? 2 : 0), retained ? 1 : 3);
            command(I2C_LL_CMD_RESTART);
            command(I2C_LL_CMD_WRITE, 1);
            command(I2C_LL_CMD_READ, size - 1);
            command(I2C_LL_CMD_READ, 1, true);
            command(I2C_LL_CMD_STOP);
            i2c_ll_update(hw);
            ctx.submitted_us = esp_timer_get_time();
            i2c_ll_start_trans(hw);
        }

        bool complete(context& ctx)
        {
            auto* hw = ctx.hw;
            uint32_t flags = hw->int_raw.val;
            if(!(flags & I2C_LL_INTR_MST_COMPLETE) ||
               flags & (I2C_LL_INTR_NACK | I2C_LL_INTR_TIMEOUT | I2C_LL_INTR_ARBITRATION) ||
               hw->sr.rxfifo_cnt != ctx.length)
            {
                return false;
            }
            ctx.completion_time_us = esp_timer_get_time();
            if(ctx.length)
            {
                i2c_ll_read_rxfifo(hw, ctx.rx, ctx.length);
            }
            return true;
        }

        /**
         * @brief 同步写入右侧 I2C 单寄存器
         *
         * @param[in] reg 寄存器地址
         * @param[in] value 寄存器值
         *
         * @note 仅用于 IMU 初始化
         */
        void write_right_sync(uint8_t reg, uint8_t value)
        {
            uint8_t data[2] = {reg, value};
            esp_err_t result = ESP_OK;
            for(uint32_t attempt = 0; attempt < 3; ++attempt)
            {
                result = i2c_master_transmit(right.dev, data, sizeof(data), 20);
                if(result == ESP_OK)
                {
                    return;
                }
                // 冷启动时 MPU 可能尚未应答。
                if(result != ESP_ERR_INVALID_RESPONSE || attempt == 2)
                {
                    break;
                }

                vTaskDelay(pdMS_TO_TICKS(10));
            }
            ESP_ERROR_CHECK(result);
        }
    } // namespace i2c

    namespace as5600
    {
        struct motor_observer
        {
            float angle_error_rad = 0.0f;
            float speed_rad_s = 0.0f;
            float disturbance_rad_s2 = 0.0f;

            float tracking_bandwidth_rad_s() const
            {
                // 三个极点一起移动，换向时不重置观测器状态。
                const float moving = fminf(fabsf(speed_rad_s) / dob::transition_rad_s, 1.0f);
                return 6.28318530718f * (dob::quiet_hz + (dob::moving_hz - dob::quiet_hz) * moving);
            }

            void update(float delta_rad, float dt, float acceleration_rad_s2, float bandwidth_rad_s)
            {
                const float acceleration = acceleration_rad_s2 + disturbance_rad_s2;
                const float predicted_delta = (speed_rad_s + 0.5f * dt * acceleration) * dt;
                const float residual = angle_error_rad + delta_rad - predicted_delta;

                // 按本次编码器间隔离散化三个重极点，残差同时修正角度、速度及扰动。
                const float pole = 1.0f / (1.0f + bandwidth_rad_s * dt);
                const float step = 1.0f - pole;
                angle_error_rad = pole * pole * pole * residual;
                speed_rad_s += acceleration * dt + (1.5f * step * step * (1.0f + pole) / dt) * residual;
                disturbance_rad_s2 += (step * step * step / (dt * dt)) * residual;
            }
        };

        constexpr uint8_t reg_raw_angle = 0x0C;

        constexpr int32_t resolution = 4096;
        constexpr int32_t half_resolution = resolution / 2;

        constexpr float two_pi = 6.28318530717958647692f;
        constexpr float count_to_rad = two_pi / static_cast<float>(resolution);

        struct state
        {
            uint8_t reg = reg_raw_angle;
            uint8_t raw[2] = {};

            bool first_sample = true;

            uint16_t last_raw = 0;
            uint64_t last_time_us = 0;

            int32_t turns = 0;
            float acceleration_rad_s2 = 0.0f;
            motor_observer observer;
        };

        state left;
        state right;

        /**
         * @brief 处理一次 AS5600 采样
         *
         * @param[in, out] encoder 编码器状态
         * @param[in] now_us 采样完成时间
         *
         * @return 编码器数据
         */
        sensor::encoder_data process(state& encoder, uint64_t now_us)
        {
            const uint16_t raw =
                static_cast<uint16_t>(((static_cast<uint16_t>(encoder.raw[0]) & 0x0F) << 8) | encoder.raw[1]);

            if(encoder.first_sample)
            {
                encoder.first_sample = false;

                encoder.last_raw = raw;
                encoder.last_time_us = now_us;

                encoder.turns = 0;
            }
            else
            {
                int32_t delta = static_cast<int32_t>(raw) - static_cast<int32_t>(encoder.last_raw);

                if(delta > half_resolution)
                {
                    delta -= resolution;
                    --encoder.turns;
                }
                else if(delta < -half_resolution)
                {
                    delta += resolution;
                    ++encoder.turns;
                }

                const uint64_t dt_us = now_us - encoder.last_time_us;

                if(dt_us != 0)
                {
                    const float dt = static_cast<float>(dt_us) * 1.0e-6f;
                    const float delta_rad = static_cast<float>(delta) * count_to_rad;

                    encoder.observer.update(delta_rad, dt, encoder.acceleration_rad_s2,
                                            encoder.observer.tracking_bandwidth_rad_s());
                }

                encoder.last_raw = raw;
                encoder.last_time_us = now_us;
            }

            sensor::encoder_data data;
            data.timestamp_us = now_us;
            data.single_turn_rad = static_cast<float>(raw) * count_to_rad;
            data.angle_rad = static_cast<float>(encoder.turns) * two_pi + data.single_turn_rad;
            data.speed_rad_s = encoder.observer.speed_rad_s;
            return data;
        }

        /**
         * @brief 发起左编码器读取
         */
        void start_left_read()
        {
            i2c::read(i2c::left, &left.reg, left.raw, sizeof(left.raw));
        }

        /**
         * @brief 发起右编码器读取
         */
        void start_right_read()
        {
            i2c::read(i2c::right, &right.reg, right.raw, sizeof(right.raw));
        }
    } // namespace as5600

    namespace mpu6050
    {
        constexpr uint8_t reg_smplrt_div = 0x19;
        constexpr uint8_t reg_config = 0x1A;
        constexpr uint8_t reg_gyro_config = 0x1B;
        constexpr uint8_t reg_accel_config = 0x1C;
        constexpr uint8_t reg_data = 0x3B;
        constexpr uint8_t reg_pwr_mgmt_1 = 0x6B;

        constexpr uint32_t calibration_samples = 1000;

        constexpr float deg2rad = 0.01745329251994329577f;

        constexpr float accel_lsb_per_g = 4096.0f;
        constexpr float gyro_lsb_per_dps = 32.8f;

        uint8_t reg = reg_data;
        uint8_t raw[14] = {};

        int64_t gyro_offset_sum[3] = {};
        float gyro_offset[3] = {};

        uint32_t calibration_count = 0;

        /**
         * @brief 读取大端有符号 16 位数据
         *
         * @param[in] data 原始数据
         *
         * @return 转换后的数值
         */
        int16_t read_i16(const uint8_t* data)
        {
            return static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) |
                                        static_cast<uint16_t>(data[1]));
        }

        /**
         * @brief 处理陀螺仪零偏校准
         *
         * @param[in] raw_gyro 原始陀螺仪数据
         *
         * @return true 校准完成
         * @return false 校准进行中
         */
        bool process_calibration(const int32_t raw_gyro[3])
        {
            if(calibration_count >= calibration_samples)
            {
                return true;
            }

            for(uint8_t i = 0; i < 3; i++)
            {
                gyro_offset_sum[i] += raw_gyro[i];
            }

            calibration_count++;

            if(calibration_count < calibration_samples)
            {
                return false;
            }

            for(uint8_t i = 0; i < 3; i++)
            {
                const float raw_offset =
                    static_cast<float>(gyro_offset_sum[i]) / static_cast<float>(calibration_samples);

                gyro_offset[i] = raw_offset / gyro_lsb_per_dps * deg2rad;
            }

            return false;
        }

        /**
         * @brief 初始化 MPU6050
         */
        void init()
        {
            i2c::set_right_address(board::imu_address);

            // 使用 X 轴陀螺仪 PLL。
            i2c::write_right_sync(reg_pwr_mgmt_1, 0x01);

            vTaskDelay(pdMS_TO_TICKS(10));

            // DLPF_CFG = 2，加速度带宽 94 Hz，陀螺仪带宽 98 Hz
            i2c::write_right_sync(reg_config, 2);

            // 1000 / (1 + 0) = 1000 Hz
            i2c::write_right_sync(reg_smplrt_div, 0x00);

            // ±1000 deg/s，32.8 LSB/(deg/s)
            i2c::write_right_sync(reg_gyro_config, 0x10);

            // ±8 g，4096 LSB/g
            i2c::write_right_sync(reg_accel_config, 0x10);

            i2c::set_right_address(board::encoder_address);
        }

        /**
         * @brief 发起 MPU6050 数据读取
         */
        void start_read()
        {
            i2c::read(i2c::right, &reg, raw, sizeof(raw));
        }

        /**
         * @brief 处理一次 MPU6050 采样
         *
         * @param[in] now_us 采样完成时间
         * @param[out] data IMU 数据
         *
         * @return true 数据有效
         * @return false 陀螺仪仍在校准
         */
        bool process(uint64_t now_us, sensor::imu_data& data)
        {
            // 16 位原码先扩展再翻转轴向，避免 -32768 取负溢出。
            int32_t raw_acc[3];
            int32_t raw_gyro[3];

            raw_acc[0] = read_i16(&raw[0]);
            raw_acc[1] = read_i16(&raw[2]);
            raw_acc[2] = read_i16(&raw[4]);

            raw_gyro[0] = read_i16(&raw[8]);
            raw_gyro[1] = read_i16(&raw[10]);
            raw_gyro[2] = read_i16(&raw[12]);

            // 坐标系调整为 X 向右，Y 向前，Z 向上
            raw_acc[0] = -raw_acc[0];
            raw_acc[1] = -raw_acc[1];
            raw_gyro[0] = -raw_gyro[0];
            raw_gyro[1] = -raw_gyro[1];

            if(!process_calibration(raw_gyro))
            {
                return false;
            }

            data.timestamp_us = now_us;

            for(uint8_t i = 0; i < 3; i++)
            {
                data.acc[i] = static_cast<float>(raw_acc[i]) / accel_lsb_per_g;

                data.gyro[i] = static_cast<float>(raw_gyro[i]) / gyro_lsb_per_dps * deg2rad - gyro_offset[i];
            }

            return true;
        }
    } // namespace mpu6050
} // namespace
namespace sensor
{
    constexpr uint32_t imu_period_us = 5000;
    namespace
    {
        constexpr uint64_t i2c_timeout_us = 2000;

        portMUX_TYPE package_lock = portMUX_INITIALIZER_UNLOCKED;

        package latest_package{};

        gptimer_handle_t imu_signal = nullptr;

        bool IRAM_ATTR wake_estimator(gptimer_handle_t, const gptimer_alarm_event_data_t*, void* arg)
        {
            BaseType_t ready = pdFALSE;
            vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(arg), &ready);
            return ready == pdTRUE;
        }

        bool right_reading_imu = false;
        uint64_t next_imu_time_us = 0;

        /**
         * @brief 发布左编码器数据
         *
         * @param[in] data 左编码器数据
         */
        void publish_left(const encoder_data& data)
        {
            portENTER_CRITICAL(&package_lock);
            latest_package.left_encoder = data;
            portEXIT_CRITICAL(&package_lock);
        }

        /**
         * @brief 发布右编码器数据
         *
         * @param[in] data 右编码器数据
         */
        void publish_right(const encoder_data& data)
        {
            portENTER_CRITICAL(&package_lock);
            latest_package.right_encoder = data;
            portEXIT_CRITICAL(&package_lock);
        }

        /**
         * @brief 发布 IMU 数据并通知控制任务
         *
         * @param[in] data IMU 数据
         */
        void publish_imu(const imu_data& data)
        {
            portENTER_CRITICAL(&package_lock);
            latest_package.imu = data;
            portEXIT_CRITICAL(&package_lock);

            // 跨核任务通知会持有调度锁并阻塞 Core 1 的采样中断。改在 Core 0 通知。
            // 计数器持续上数，重装已过去的比较值 0 会立即触发单次报警。
            if(auto signal = __atomic_load_n(&imu_signal, __ATOMIC_ACQUIRE))
            {
                const gptimer_alarm_config_t alarm{};
                gptimer_set_alarm_action(signal, &alarm);
            }
        }

        /**
         * @brief 处理左编码器事务完成
         */
        void handle_left_encoder()
        {
            i2c::left.pending = false;
            const auto stamp = i2c::left.completion_time_us;
            as5600::start_left_read();
            publish_left(as5600::process(as5600::left, stamp));
        }

        /**
         * @brief 处理右编码器事务完成
         */
        void handle_right_encoder()
        {
            i2c::right.pending = false;

            const uint64_t now_us = i2c::right.completion_time_us;

            // 到达 IMU 采样时刻时，暂时切换到 MPU6050
            if(now_us >= next_imu_time_us)
            {
                do
                {
                    next_imu_time_us += imu_period_us;
                } while(now_us >= next_imu_time_us);

                right_reading_imu = true;
                i2c::right.address = board::imu_address;
                mpu6050::start_read();
            }
            else
            {
                as5600::start_right_read();
            }
            // FIFO 仅在下一次 complete 中取出，可安全地边传输边解析上一帧。
            publish_right(as5600::process(as5600::right, now_us));
        }

        /**
         * @brief 处理 MPU6050 事务完成
         */
        void handle_imu()
        {
            i2c::right.pending = false;

            const uint64_t imu_time = i2c::right.completion_time_us;
            // 两块缓冲相互独立，先发起下一次编码器传输，再处理 IMU。
            i2c::right.address = board::encoder_address;
            right_reading_imu = false;
            as5600::start_right_read();
            imu_data data{};
            if(mpu6050::process(imu_time, data))
            {
                publish_imu(data);
            }
        }

        /**
         * @brief 检查异步 I2C 事务超时
         *
         * @param[in] allow_recovery 是否允许执行总线恢复
         */
        void recover_stalled_transactions(bool allow_recovery)
        {
            if(!allow_recovery)
            {
                return;
            }

            const uint64_t now_us = esp_timer_get_time();

            if(i2c::left.pending && now_us - i2c::left.submitted_us > i2c_timeout_us)
            {
                i2c::rebuild(i2c::left);
                as5600::start_left_read();
            }

            if(i2c::right.pending && now_us - i2c::right.submitted_us > i2c_timeout_us)
            {
                i2c::rebuild(i2c::right);

                right_reading_imu = false;
                next_imu_time_us = now_us + imu_period_us;

                as5600::start_right_read();
            }
        }
    } // namespace

    /**
     * @brief 初始化传感器模块
     *
     * @return true 初始化成功
     * @return false 编码器配置回读不匹配
     *
     * @note 初始化与后续 poll() 均由 Core 1 电机任务执行。
     */
    bool init()
    {
        i2c::init();
        mpu6050::init();
        for(uint32_t i = 0; i < 2; ++i)
        {
            auto& ctx = i == 0 ? i2c::left : i2c::right;
            uint8_t reg = 0x07, config[2] = {};
            // 冷启动时实测首读偶发 NACK，重新发起一次。
            auto err = i2c_master_transmit_receive(ctx.dev, &reg, 1, config, 2, 20);
            if(err == ESP_ERR_INVALID_RESPONSE)
            {
                err = i2c_master_transmit_receive(ctx.dev, &reg, 1, config, 2, 20);
            }
            ESP_ERROR_CHECK(err);
            // 仅写易失 CONF，保持正常功耗、无迟滞和 SF=11，不烧录 OTP。
            const uint8_t command[3] = {0x07, 0x03, 0x00};
            ESP_ERROR_CHECK(i2c_master_transmit(ctx.dev, command, sizeof(command), 20));
            ESP_ERROR_CHECK(i2c_master_transmit_receive(ctx.dev, &reg, 1, config, 2, 20));
            if(config[0] != 0x03 || config[1] != 0x00)
            {
                return false;
            }
            ctx.pending = false;
        }

        next_imu_time_us = esp_timer_get_time() + imu_period_us;

        as5600::start_left_read();
        as5600::start_right_read();

        return true;
    }

    /**
     * @brief 处理传感器事件并推进异步采样
     *
     * @param[in] allow_recovery 是否允许恢复 I2C 总线
     *
     * @note 不等待任务通知，不创建任务
     *       总线恢复只在 allow_recovery 为 true 时执行
     */
    void poll(bool allow_recovery)
    {
        if(i2c::complete(i2c::left))
        {
            handle_left_encoder();
            // 两条总线都完成时，对第二条延后一轮轮询，优先检查新电流。
            if(!allow_recovery)
            {
                return;
            }
        }

        if(i2c::complete(i2c::right))
        {
            if(right_reading_imu)
            {
                handle_imu();
            }
            else
            {
                handle_right_encoder();
            }
        }

        recover_stalled_transactions(allow_recovery);
    }

    /**
     * @brief Core 1 在电流环更新后设置下一次编码器预测的电流输入。
     * @param index 左轮 0，右轮 1。
     * @param encoder_signed_iq_a 编码器正方向的实测 q 轴电流，单位 A。
     */
    void set_motor_current(uint8_t index, float encoder_signed_iq_a)
    {
        auto& encoder = index == 0 ? as5600::left : as5600::right;
        encoder.acceleration_rad_s2 = dob::b0 * encoder_signed_iq_a;
    }

    /**
     * @brief 由 Core 1 读取最近一次编码器更新估计的扰动。
     * @param index 左轮 0，右轮 1。
     * @return 编码器正方向的等效扰动电流，单位 A。
     */
    float disturbance_current(uint8_t index)
    {
        const auto& encoder = index == 0 ? as5600::left : as5600::right;
        return encoder.observer.disturbance_rad_s2 * (1.0f / dob::b0);
    }

    /**
     * @brief 在 Core 1 两次轮询之间读取本核持有的编码器状态。
     * @param[out] encoders 左、右轮的时间戳、角度和速度。
     */
    void get_encoders(encoder_data (&encoders)[2])
    {
        encoders[0] = latest_package.left_encoder;
        encoders[1] = latest_package.right_encoder;
    }

    /**
     * @brief 阻塞等待新的 IMU 数据
     *
     * @note 最长等待 10 ms，唤醒后仍按真实时间戳判断数据是否更新。
     *
     * @note 仅供一个控制任务等待
     */
    void wait_for_imu()
    {
        // 唯一的等待任务固定在 Core 0，由它分配中断。
        if(!imu_signal)
        {
            gptimer_handle_t timer;
            gptimer_config_t config{};
            config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
            config.direction = GPTIMER_COUNT_UP;
            config.resolution_hz = 1000000;
            ESP_ERROR_CHECK(gptimer_new_timer(&config, &timer));
            gptimer_event_callbacks_t callbacks{};
            callbacks.on_alarm = wake_estimator;
            ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &callbacks, xTaskGetCurrentTaskHandle()));
            ESP_ERROR_CHECK(gptimer_enable(timer));
            ESP_ERROR_CHECK(gptimer_start(timer));
            __atomic_store_n(&imu_signal, timer, __ATOMIC_RELEASE);
        }

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
    }

    /**
     * @brief 获取最新传感器数据
     *
     * @param[out] snapshot 传感器数据快照
     *
     * @return true IMU 已发布有效数据
     * @return false IMU 尚未完成校准
     */
    bool get_package(package& snapshot)
    {
        portENTER_CRITICAL(&package_lock);
        snapshot = latest_package;
        portEXIT_CRITICAL(&package_lock);

        return snapshot.imu.timestamp_us != 0;
    }
} // namespace sensor
