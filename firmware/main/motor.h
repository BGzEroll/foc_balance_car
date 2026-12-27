#pragma once
#include <stdint.h>

namespace motor
{
    constexpr uint32_t command_timeout_us = 20000;

    bool init();
    bool get_directions(float (&direction)[2]);
    bool set_iq(float left_a, float right_a);
    void emergency_stop();
} // namespace motor
