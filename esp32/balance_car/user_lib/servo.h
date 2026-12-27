#pragma once
#include <stdint.h>

// 直接电流固件的唯一上层接口。轮角、轮速、Iq 均以驱动车身向前为正。
namespace servo
{
    struct Wheel
    {
        uint64_t encoder_us, current_us;
        float angle_rad, speed_rad_s, id_A, iq_A;
    };

    struct State
    {
        uint64_t timestamp_us, imu_us, bus_us;
#ifdef FOC_BENCH
        uint32_t estimate_us;
#endif
        uint64_t command_us;
        uint32_t command_sequence;
        // ESKF 欧拉角，机体系 X 向右、Y 向前、Z 向上。加速度含重力。
        float attitude_rad[3], gyro_rad_s[3], acceleration_g[3];
        Wheel wheel[2];
        float bus_V;
    };

    bool init();
    bool read(State &state);
    bool publish(float left_A, float right_A);
    void stop();
} // namespace servo
