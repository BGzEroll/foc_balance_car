#pragma once
#include <stdint.h>

namespace motor
{
    constexpr uint32_t command_timeout_us = 20000;

    struct feedback
    {
        struct wheel
        {
            float iq_a;
            float request_a;
            float compensation_a;
        };
        wheel wheels[2]; // 左、右，车体前进为正
        float bus_v;
    };

    bool init();
    void get_feedback(feedback &snapshot);
    bool get_directions(float (&direction)[2]);
    bool set_iq(float left_a, float right_a);
    void emergency_stop();
} // namespace motor
