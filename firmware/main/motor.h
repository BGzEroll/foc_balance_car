#pragma once

namespace motor
{
    bool init();
    bool get_directions(float (&direction)[2]);
    bool set_iq(float left_a, float right_a);
    void emergency_stop();
} // namespace motor
