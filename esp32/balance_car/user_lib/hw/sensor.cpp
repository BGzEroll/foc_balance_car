#include "sensor.h"
#include "timing.h"
#include "motor_observer.h"
#include "dob_probe.h"
#include "dmp_probe.h"
#include "dmp/firmware.h"
#include "dmp/quaternion.h"
#include <algorithm>
#include <cstring>

#include "sys_time.h"
#include <math.h>
#include <cstdio>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace i2c
{
    uint32_t retained_pointer = 1;
    constexpr uint32_t LEFT_DONE = (1U << 0);
    constexpr uint32_t RIGHT_DONE = (1U << 1);

    namespace
    {
        constexpr i2c_port_num_t LEFT_PORT = 0;
        constexpr i2c_port_num_t RIGHT_PORT = 1;

        constexpr gpio_num_t LEFT_SDA = GPIO_NUM_37;
        constexpr gpio_num_t LEFT_SCL = GPIO_NUM_36;

        constexpr gpio_num_t RIGHT_SDA = GPIO_NUM_8;
        constexpr gpio_num_t RIGHT_SCL = GPIO_NUM_9;

        constexpr uint32_t LEFT_FREQ_HZ = 400000;
        constexpr uint32_t RIGHT_FREQ_HZ = 400000;

        constexpr uint16_t DEFAULT_ADDRESS = 0x36;

        struct context
        {
            i2c_master_bus_handle_t bus = nullptr;
            i2c_master_dev_handle_t dev = nullptr;

            uint32_t notify_bit = 0;
            volatile uint64_t completion_time_us = 0;
            uint64_t submitted_us = 0;
            bool pending = false;
            bool encoder_pointer = false;
            uint16_t address = DEFAULT_ADDRESS;
        };

        context left;
        context right;

        TaskHandle_t task_handle = nullptr;

        /**
         * @brief I2C 异步事务完成回调
         *
         * @param[in] arg I2C 上下文
         *
         * @return true 已唤醒高优先级任务
         * @return false 未唤醒高优先级任务
         */
        bool done_callback(
            i2c_master_dev_handle_t,
            const i2c_master_event_data_t *,
            void *arg)
        {
            auto *ctx = static_cast<context *>(arg);

            ctx->completion_time_us = sys_time::get_us_tick();

            BaseType_t task_woken = pdFALSE;
            xTaskNotifyFromISR(
                task_handle,
                ctx->notify_bit,
                eSetBits,
                &task_woken);

            if(task_woken == pdTRUE)
            {
                portYIELD_FROM_ISR();
            }

            return task_woken == pdTRUE;
        }

        void enable_async(context &ctx)
        {
            i2c_master_event_callbacks_t callbacks{};
            callbacks.on_trans_done = done_callback;
            ESP_ERROR_CHECK(i2c_master_register_event_callbacks(ctx.dev,&callbacks,&ctx));
        }

        /**
         * @brief 初始化 I2C 总线
         *
         * @param[in, out] ctx I2C 上下文
         * @param[in] port I2C 控制器
         * @param[in] sda SDA 引脚
         * @param[in] scl SCL 引脚
         * @param[in] frequency 总线频率
         * @param[in] notify_bit 任务通知位
         */
        void init_bus(
            context &ctx,
            i2c_port_num_t port,
            gpio_num_t sda,
            gpio_num_t scl,
            uint32_t frequency,
            uint32_t notify_bit,
            bool asynchronous = true)
        {
            ctx.notify_bit = notify_bit;
            ctx.encoder_pointer = false;
            ctx.address = DEFAULT_ADDRESS;

            i2c_master_bus_config_t bus_config{};
            bus_config.i2c_port = port;
            bus_config.sda_io_num = sda;
            bus_config.scl_io_num = scl;
            bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
            bus_config.glitch_ignore_cnt = 7;
            bus_config.trans_queue_depth = asynchronous ? 1 : 0;

            ESP_ERROR_CHECK(
                i2c_new_master_bus(
                    &bus_config,
                    &ctx.bus));

            i2c_device_config_t dev_config{};
            dev_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
            dev_config.device_address = DEFAULT_ADDRESS;
            dev_config.scl_speed_hz = frequency;

            ESP_ERROR_CHECK(
                i2c_master_bus_add_device(
                    ctx.bus,
                    &dev_config,
                    &ctx.dev));

            if(asynchronous) enable_async(ctx);
        }
    }

    /**
     * @brief 初始化传感器 I2C
     *
     * @param[in] sensor_task Sensor 任务句柄
     */
    void init(TaskHandle_t sensor_task)
    {
        task_handle = sensor_task;

        init_bus(
            left,
            LEFT_PORT,
            LEFT_SDA,
            LEFT_SCL,
            LEFT_FREQ_HZ,
            LEFT_DONE, false);

        init_bus(
            right,
            RIGHT_PORT,
            RIGHT_SDA,
            RIGHT_SCL,
            RIGHT_FREQ_HZ,
            RIGHT_DONE, false);
        // The MCU may reset mid-read while the sensors remain powered.
        // Complete bus clear before the first addressed initialization transfer.
        ESP_ERROR_CHECK(i2c_master_bus_reset(left.bus));
        ESP_ERROR_CHECK(i2c_master_bus_reset(right.bus));
    }

    /**
     * @brief 重建 I2C 总线及设备
     *
     * @param[in, out] ctx I2C 上下文
     *
     * @note 仅允许在所有者任务中调用
     */
    void rebuild(context &ctx)
    {
        ESP_ERROR_CHECK(i2c_master_bus_reset(ctx.bus));
        ESP_ERROR_CHECK(i2c_master_bus_rm_device(ctx.dev));
        ESP_ERROR_CHECK(i2c_del_master_bus(ctx.bus));

        ctx.bus = nullptr;
        ctx.dev = nullptr;
        ctx.pending = false;
        ctx.completion_time_us = 0;
        ctx.submitted_us = 0;

        ulTaskNotifyValueClear(nullptr, ctx.notify_bit);

        if(&ctx == &left)
        {
            init_bus(
                ctx,
                LEFT_PORT,
                LEFT_SDA,
                LEFT_SCL,
                LEFT_FREQ_HZ,
                LEFT_DONE);
        }
        else
        {
            init_bus(
                ctx,
                RIGHT_PORT,
                RIGHT_SDA,
                RIGHT_SCL,
                RIGHT_FREQ_HZ,
                RIGHT_DONE);
        }
    }

    /**
     * @brief 修改右侧 I2C 设备地址
     *
     * @param[in] address 设备地址
     */
    void set_right_address(uint16_t address)
    {
        ESP_ERROR_CHECK(
            i2c_master_device_change_address(
                right.dev,
                address,
                -1));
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
    void read(context &ctx, const uint8_t *reg, uint8_t *data, size_t size)
    {

        ctx.submitted_us = sys_time::get_us_tick();
        ctx.pending = true;

        // 超时由 sensor::poll() 统一检测与恢复
        // 不能在这里等待事务完成
        const bool encoder = ctx.address == DEFAULT_ADDRESS;
        if(encoder && *reg == 0x0C && ctx.encoder_pointer &&
           __atomic_load_n(&retained_pointer, __ATOMIC_RELAXED))
        {
            i2c_master_receive(ctx.dev, data, size, 0);
            return;
        }
        if(encoder) ctx.encoder_pointer = *reg == 0x0C;
        i2c_master_transmit_receive(
            ctx.dev,
            reg,
            1,
            data,
            size,
            0);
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
        esp_err_t result=ESP_OK;
        for(unsigned attempt=0;attempt<3;++attempt)
        {
            result=i2c_master_transmit(right.dev,data,sizeof(data),20);
            if(result==ESP_OK) return;
            // Observed on cold startup: MPU can NACK before it is ready.
            if(result!=ESP_ERR_INVALID_RESPONSE || attempt==2) break;
            printf("IMU_CONFIG_RETRY 0x%02x 0x%x\n",reg,unsigned(result));
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        ESP_ERROR_CHECK(result);
    }
}

namespace as5600
{
    constexpr uint16_t ADDRESS = 0x36;

    namespace
    {
        constexpr uint8_t REG_RAW_ANGLE = 0x0C;

        constexpr int32_t RESOLUTION = 4096;
        constexpr int32_t HALF_RESOLUTION = RESOLUTION / 2;

        constexpr float TWO_PI = 6.28318530717958647692f;
        constexpr float COUNT_TO_RAD = TWO_PI / static_cast<float>(RESOLUTION);
        // 以带轮台架辨识的 Kt/J 为两轮的标称值，单位 (rad/s²)/A。
        constexpr float ACCELERATION_PER_AMP = 440.0f;

        struct state
        {
            uint8_t reg = REG_RAW_ANGLE;
            uint8_t raw[2] = {};

            bool first_sample = true;

            uint16_t last_raw = 0;
            uint64_t last_time_us = 0;

            int32_t turns = 0;
            float acceleration_rad_s2 = 0.0f;
            motor_observer::state observer;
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
        sensor::encoder_data process(state &encoder, uint64_t now_us)
        {
            const uint16_t raw =
                static_cast<uint16_t>(
                    ((static_cast<uint16_t>(encoder.raw[0]) & 0x0F) << 8) |
                    encoder.raw[1]);

            if(encoder.first_sample)
            {
                encoder.first_sample = false;

                encoder.last_raw = raw;
                encoder.last_time_us = now_us;

                encoder.turns = 0;
            }
            else
            {
                int32_t delta =
                    static_cast<int32_t>(raw) -
                    static_cast<int32_t>(encoder.last_raw);

                if(delta > HALF_RESOLUTION)
                {
                    delta -= RESOLUTION;
                    --encoder.turns;
                }
                else if(delta < -HALF_RESOLUTION)
                {
                    delta += RESOLUTION;
                    ++encoder.turns;
                }

                const uint64_t dt_us = now_us - encoder.last_time_us;

                if(dt_us != 0)
                {
                    const float dt = static_cast<float>(dt_us) * 1.0e-6f;
                    const float delta_rad = static_cast<float>(delta) * COUNT_TO_RAD;

                    encoder.observer.update(delta_rad, dt, encoder.acceleration_rad_s2,
                                            encoder.observer.tracking_bandwidth_rad_s());
                }

                encoder.last_raw = raw;
                encoder.last_time_us = now_us;
            }

            sensor::encoder_data data;
            data.timestamp_us = now_us;
            data.single_turn_rad = static_cast<float>(raw) * COUNT_TO_RAD;
            data.angle_rad = static_cast<float>(encoder.turns) * TWO_PI +
                             data.single_turn_rad;
            data.speed_rad_s = encoder.observer.speed_rad_s;
            dob_probe::capture(&encoder == &left ? 0U : 1U, now_us, data.angle_rad,
                encoder.acceleration_rad_s2 / ACCELERATION_PER_AMP, data.speed_rad_s,
                encoder.observer.disturbance_rad_s2 / ACCELERATION_PER_AMP);

            return data;
        }
    }

    /**
     * @brief 发起左编码器读取
     */
    void start_left_read()
    {
        i2c::read(
            i2c::left,
            &left.reg,
            left.raw,
            sizeof(left.raw));
    }

    /**
     * @brief 发起右编码器读取
     */
    void start_right_read()
    {
        i2c::read(
            i2c::right,
            &right.reg,
            right.raw,
            sizeof(right.raw));
    }
}

namespace mpu6050
{
    constexpr uint16_t ADDRESS = 0x68;
    namespace
    {
        constexpr uint8_t REG_COUNT=0x72, REG_FIFO=0x74;
        constexpr unsigned PACKET_BYTES=22;
        enum class stage { count, packet, reset
#if CONFIG_BALANCE_DIAGNOSTICS
            , raw
#endif
        };
        stage reading=stage::count;
        uint8_t count_bytes[2]{}, fifo[44]{};
        unsigned packets=0;
#if CONFIG_BALANCE_DIAGNOSTICS
        bool raw_requested=false;
        uint8_t raw_gyro[6];
#endif
        uint64_t count_time=0, ready_after=0;
        sensor::imu_data measured{};
        bool fifo_dirty=false, ready=false;
        uint64_t settled_since=0;
        // Attitude-task state: only resets the heading origin, not the running DMP.
        bool reset_heading=true;
        float heading_origin=0;

        void memory(uint16_t address, const uint8_t *data, size_t size)
        {
            while(size)
            {
                const size_t n=std::min(size,std::min(size_t(16),size_t(256-(address&255))));
                i2c::write_right_sync(0x6d,address>>8);
                i2c::write_right_sync(0x6e,address&255);
                uint8_t command[17]={0x6f};
                memcpy(command+1,data,n);
                ESP_ERROR_CHECK(i2c_master_transmit(i2c::right.dev,command,n+1,20));
                i2c::write_right_sync(0x6e,address&255);
                uint8_t check[16]; const uint8_t reg=0x6f;
                ESP_ERROR_CHECK(i2c_master_transmit_receive(i2c::right.dev,&reg,1,check,n,20));
                ESP_ERROR_CHECK(memcmp(check,data,n)==0 ? ESP_OK : ESP_ERR_INVALID_RESPONSE);
                address+=n;data+=n;size-=n;
            }
        }

        void reset_fifo()
        {
            static const uint8_t command[]={0x6a,0xc4};
            reading=stage::reset;
            fifo_dirty=false;
            ++measured.fifo_resets;
            i2c::right.submitted_us=sys_time::get_us_tick();
            i2c::right.pending=true;
            i2c_master_transmit(i2c::right.dev,command,sizeof(command),0);
        }
    }

    void init()
    {
        i2c::set_right_address(ADDRESS);
        i2c::write_right_sync(0x6b,0x80);
        vTaskDelay(pdMS_TO_TICKS(100));
        i2c::write_right_sync(0x6a,0x07);
        vTaskDelay(pdMS_TO_TICKS(100));
        i2c::write_right_sync(0x6b,0x01);
        i2c::write_right_sync(0x6c,0x00);
        i2c::write_right_sync(0x38,0x00);
        i2c::write_right_sync(0x23,0x00);
        i2c::write_right_sync(0x19,4); // 1 kHz / 5 = 200 Hz DMP input.
        i2c::write_right_sync(0x1a,2); // Keep the existing 98 Hz gyro low-pass.
        i2c::write_right_sync(0x1b,0x18); // MotionApps gyro scale: +/-2000 deg/s.
        i2c::write_right_sync(0x1c,0x00); // MotionApps accelerometer scale: +/-2 g.
        memory(0,dmp::firmware,sizeof(dmp::firmware));
        const uint8_t rate[]={0,0}; memory(534,rate,sizeof(rate)); // 200 / (1 + 0).
        const uint8_t fifo_fields[]={0xa3,0xa3,0xa3,0xa3,0xc4,0xcc,0xc6,0xa3,0xa3,0xa3};
        memory(2727,fifo_fields,sizeof(fifo_fields)); // Quaternion + calibrated gyro, no accel.
        const uint8_t calibrated_gyro[]={0xb2,0x8b,0xb6,0x9b};
        memory(2722,calibrated_gyro,sizeof(calibrated_gyro));
        // Existing board mounting: X/Y inverted, Z unchanged (orientation scalar 172).
        const uint8_t gyro_axes[]={0x4c,0xcd,0x6c}, accel_axes[]={0x0c,0xc9,0x2c};
        const uint8_t gyro_sign[]={0x37,0x57,0x76}, accel_sign[]={0x27,0x47,0x66};
        memory(1062,gyro_axes,3);memory(1066,accel_axes,3);
        memory(1088,gyro_sign,3);memory(1073,accel_sign,3);
        const uint8_t continuous[]={0xd8,0xb1,0xb9,0xf3,0x8b,0xa3,0x91,0xb6,0x09,0xb4,0xd9};
        memory(2690,continuous,sizeof(continuous));
        i2c::write_right_sync(0x70,0x04);
        i2c::write_right_sync(0x71,0x00);
        i2c::write_right_sync(0x6a,0xc0);
        i2c::write_right_sync(0x6a,0xc4);
        i2c::write_right_sync(0x38,0x02);
        ready_after=sys_time::get_us_tick()+8000000;
        printf("DMP_CONFIG hz=200 bytes=22 quaternion_calibrated_gyro=1 image=%u warmup_ms=8000\n",unsigned(sizeof(dmp::firmware)));
        i2c::set_right_address(as5600::ADDRESS);
    }

    void start_read()
    {
        if(fifo_dirty) {reset_fifo();return;}
        reading=stage::count;
        i2c::read(i2c::right,&REG_COUNT,count_bytes,sizeof(count_bytes));
    }

#if CONFIG_BALANCE_DIAGNOSTICS
    bool raw_pending() {return raw_requested;}
    void start_raw_read() {
        static constexpr uint8_t reg=0x43;
        reading=stage::raw;
        i2c::read(i2c::right,&reg,raw_gyro,sizeof(raw_gyro));
    }
#endif

    // True means another MPU transfer is pending; keep the bus at the MPU address.
    bool complete(uint64_t now, uint64_t &next_poll)
    {
#if CONFIG_BALANCE_DIAGNOSTICS
        if(reading==stage::raw) {
            timing::record(timing::IMU_RAW,now-i2c::right.submitted_us);
            dmp_probe::raw_sample(now,raw_gyro);
            raw_requested=false;
            return false;
        }
#endif
        timing::record(reading==stage::count ? timing::IMU_COUNT : timing::IMU_FIFO,
                       now-i2c::right.submitted_us);
        if(reading==stage::count)
        {
            count_time=now;
            measured.fifo_bytes=(uint16_t(count_bytes[0])<<8)|count_bytes[1];
            packets=measured.fifo_bytes/PACKET_BYTES;
            if(!packets) {++measured.empty_reads;next_poll=now+200;return false;}
            if(packets>2) {reset_fifo();return true;}
            reading=stage::packet;
            i2c::read(i2c::right,&REG_FIFO,fifo,packets*PACKET_BYTES);
            return true;
        }
        next_poll=reading==stage::packet ? count_time+4650 : now+1000;
        return false;
    }

    bool process(uint64_t now, sensor::imu_data &out)
    {
#if CONFIG_BALANCE_DIAGNOSTICS
        if(reading==stage::raw) {
            dmp_probe::record(measured,as5600::left.observer.speed_rad_s,as5600::right.observer.speed_rad_s);
            return false;
        }
#endif
        if(reading!=stage::packet) return false;
#if CONFIG_BALANCE_DIAGNOSTICS
        const uint64_t began=sys_time::get_us_tick();
#endif
        if(!dmp::decode(fifo+(packets-1)*PACKET_BYTES,measured.quaternion,measured.quaternion_norm))
        {
            ++measured.bad_packets;
            fifo_dirty=true;
            return false;
        }
        measured.sequence+=packets;
        measured.dropped_packets+=packets-1;
        dmp::euler(measured.quaternion,measured.angle);
        dmp::calibrated_gyro(fifo+(packets-1)*PACKET_BYTES+16,measured.gyro);
        // Motor alignment must not interrupt the DMP initial zero-rate settling.
        // This is a startup stillness check, not a claimed DMP calibration-status bit.
        if(!ready)
        {
            const float rate=fmaxf(fabsf(measured.gyro[0]),
                fmaxf(fabsf(measured.gyro[1]),fabsf(measured.gyro[2])));
            if(now<ready_after || rate>0.02f) settled_since=0;
            else if(!settled_since) settled_since=now;
            else ready=now-settled_since>=1000000;
        }
        const bool publish=ready;
#if CONFIG_BALANCE_DIAGNOSTICS
        raw_requested=publish && dmp_probe::needs_raw();
#endif
        if(measured.timestamp_us) {
            const uint64_t dt=now-measured.timestamp_us;
            timing::record(timing::IMU_JITTER,dt>5000 ? dt-5000 : 5000-dt);
        }
        measured.timestamp_us=now;
        out=measured;
#if CONFIG_BALANCE_DIAGNOSTICS
        timing::record(timing::DMP_DECODE,sys_time::get_us_tick()-began);
#endif
        return publish;
    }

    void reset_attitude() {reset_heading=true;}
    bool update_attitude(sensor::package &snapshot)
    {
        auto &imu=snapshot.imu;
        if(!imu.timestamp_us) return false;
        if(reset_heading) {heading_origin=imu.angle[2];reset_heading=false;}
        imu.angle[2]=remainderf(imu.angle[2]-heading_origin,2*M_PI);
        return true;
    }
}

namespace sensor
{
    namespace
    {
        constexpr uint64_t MPU_PERIOD_US = 5000;
        constexpr uint64_t I2C_TIMEOUT_US = 2000;

        portMUX_TYPE package_lock = portMUX_INITIALIZER_UNLOCKED;

        package latest_package{};

        TaskHandle_t owner_task = nullptr;
        bool initialized = false;

        bool right_reading_imu = false;
        uint64_t next_imu_time_us = 0;

        /**
         * @brief 发布左编码器数据
         *
         * @param[in] data 左编码器数据
         */
        void publish_left(const encoder_data &data)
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
        void publish_right(const encoder_data &data)
        {
            portENTER_CRITICAL(&package_lock);
            latest_package.right_encoder = data;
            portEXIT_CRITICAL(&package_lock);
        }

        /**
         * @brief 发布独立 200 Hz DMP 数据
         *
         * @param[in] data IMU 数据
         */
        void publish_imu(const imu_data &data)
        {
            portENTER_CRITICAL(&package_lock);
            latest_package.imu = data;
            portEXIT_CRITICAL(&package_lock);
        }

        /**
         * @brief 处理左编码器事务完成
         */
        void handle_left_encoder()
        {
            timing::record(timing::XFER_L, i2c::left.completion_time_us-i2c::left.submitted_us);
            timing::record(timing::GAP_L, i2c::left.completion_time_us-as5600::left.last_time_us);
            i2c::left.pending = false;
            publish_left(as5600::process(as5600::left, i2c::left.completion_time_us));
            as5600::start_left_read();
        }

        /**
         * @brief 处理右编码器事务完成
         */
        void handle_right_encoder()
        {
            i2c::right.pending = false;

            const uint64_t now_us = i2c::right.completion_time_us;
            timing::record(timing::XFER_R, now_us-i2c::right.submitted_us);
            timing::record(timing::GAP_R, now_us-as5600::right.last_time_us);
            publish_right(as5600::process(as5600::right, now_us));

#if CONFIG_BALANCE_DIAGNOSTICS
            // The diagnostic comparison runs AFTER an encoder read; never extend
            // the normal COUNT+FIFO interval by chaining a third MPU transfer.
            if(mpu6050::raw_pending()) {
                right_reading_imu=true;
                i2c::set_right_address(mpu6050::ADDRESS);
                mpu6050::start_raw_read();
                return;
            }
#endif
            // 到达 IMU 采样时刻时，暂时切换到 MPU6050
            if(now_us >= next_imu_time_us)
            {
                right_reading_imu = true;
                i2c::set_right_address(mpu6050::ADDRESS);
                mpu6050::start_read();

                return;
            }

            as5600::start_right_read();
        }

        /**
         * @brief 处理 MPU6050 事务完成
         */
        void handle_imu()
        {
            i2c::right.pending = false;

            const uint64_t imu_time = i2c::right.completion_time_us;
            if(mpu6050::complete(imu_time,next_imu_time_us)) return;
            // Buffers are distinct: start the next encoder transfer before conversion/notification.
            i2c::set_right_address(as5600::ADDRESS);
            right_reading_imu = false;
            as5600::start_right_read();
            imu_data data{};
            if(mpu6050::process(imu_time, data))
            {
#if CONFIG_BALANCE_DIAGNOSTICS
                if(!mpu6050::raw_pending())
#endif
                dmp_probe::record(data,as5600::left.observer.speed_rad_s,
                                 as5600::right.observer.speed_rad_s);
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

            const uint64_t now_us = sys_time::get_us_tick();

            if(i2c::left.pending &&
               now_us - i2c::left.submitted_us > I2C_TIMEOUT_US)
            {
                i2c::rebuild(i2c::left);
                as5600::start_left_read();
            }

            if(i2c::right.pending &&
               now_us - i2c::right.submitted_us > I2C_TIMEOUT_US)
            {
                i2c::rebuild(i2c::right);

                right_reading_imu = false;
                next_imu_time_us = now_us + MPU_PERIOD_US;

                as5600::start_right_read();
            }
        }
    }

    /**
     * @brief 初始化传感器模块
     *
     * @return true 初始化成功
     * @return false 当前任务不符合所有权要求
     *
     * @note 不创建任务。初始化与后续 poll() 必须由同一任务执行
     */
    bool init()
    {
        const TaskHandle_t current_task = xTaskGetCurrentTaskHandle();

        if(initialized)
        {
            return owner_task == current_task;
        }

        owner_task = current_task;

        i2c::init(owner_task);
        mpu6050::init();
        for(unsigned i=0;i<2;++i)
        {
            auto &ctx=i==0 ? i2c::left : i2c::right;
            uint8_t reg=0x07, config[2]={};
            ESP_ERROR_CHECK(i2c_master_transmit_receive(ctx.dev,&reg,1,config,2,20));
            const uint8_t before=config[0];
            // Fixed hardware: normal power, no hysteresis/fast-filter threshold, SF=11.
            // Configure volatile CONF only; never burn OTP.
            const uint8_t command[3]={0x07,0x03,0x00};
            ESP_ERROR_CHECK(i2c_master_transmit(ctx.dev,command,sizeof(command),20));
            ESP_ERROR_CHECK(i2c_master_transmit_receive(ctx.dev,&reg,1,config,2,20));
            printf("ENCODER_CONFIG %u 0x%02x -> 0x%02x%02x\n",i,before,config[0],config[1]);
            if(config[0]!=0x03 || config[1]!=0x00) return false;
            ctx.pending=false;
        }
        // Initialization is synchronous. Only runtime sampling uses callbacks.
        i2c::rebuild(i2c::left);
        i2c::rebuild(i2c::right);

        next_imu_time_us =
            sys_time::get_us_tick() + MPU_PERIOD_US;

        as5600::start_left_read();
        as5600::start_right_read();

        initialized = true;

        return true;
    }

    /**
     * @brief 处理传感器事件并推进异步采样
     *
     * @param[in] notifications 调用方收到的任务通知位
     * @param[in] allow_recovery 是否允许恢复 I2C 总线
     *
     * @note 不等待任务通知，不创建任务
     *       总线恢复只在 allow_recovery 为 true 时执行
     */
    void poll(uint32_t notifications, bool allow_recovery)
    {
        if(!initialized ||
           owner_task != xTaskGetCurrentTaskHandle())
        {
            return;
        }

        if(notifications & i2c::LEFT_DONE)
        {
            handle_left_encoder();
        }

        if(notifications & i2c::RIGHT_DONE)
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

    // 由拥有编码器状态的 FOC 任务调用。
    void use_retained_pointer(bool enabled)
    {
        __atomic_store_n(&i2c::retained_pointer, enabled ? 1U : 0U, __ATOMIC_RELEASE);
    }

    void set_motor_current(uint32_t index, float encoder_signed_iq_A)
    {
        auto &encoder = index == 0 ? as5600::left : as5600::right;
        encoder.acceleration_rad_s2 = as5600::ACCELERATION_PER_AMP * encoder_signed_iq_A;
    }

    float disturbance_current(uint32_t index)
    {
        const auto &encoder = index == 0 ? as5600::left : as5600::right;
        return encoder.observer.disturbance_rad_s2 * (1.0f / as5600::ACCELERATION_PER_AMP);
    }

    void get_encoders(encoder_data (&encoders)[2])
    {
        encoders[0] = latest_package.left_encoder;
        encoders[1] = latest_package.right_encoder;
    }

    /**
     * @brief 获取最新传感器数据
     *
     * @param[out] snapshot 传感器数据快照
     *
     * @return true IMU 已发布有效数据
     * @return false IMU 尚未完成校准
     */
    bool get_package(package &snapshot)
    {
        portENTER_CRITICAL(&package_lock);
        snapshot = latest_package;
        portEXIT_CRITICAL(&package_lock);

        return snapshot.imu.timestamp_us != 0;
    }

    // DMP already fused attitude; apply only the run-relative heading origin.
    bool update_attitude(package &snapshot)
    {
        return mpu6050::update_attitude(snapshot);
    }

    /**
     * @brief 重新初始化姿态估计
     *
     * @note 转发到 MPU6050，须由姿态控制任务调用
     */
    void reset_attitude()
    {
        mpu6050::reset_attitude();
    }
}
