#ifndef GAMEPAD_H
#define GAMEPAD_H

#include <stdint.h>

namespace gamepad
{
    enum class button_action { NONE, START, STOP };

    // Xbox BLE 16-byte input report: byte 13, LB bit 6 / RB bit 7.
    inline button_action shoulder_action(uint8_t previous, uint8_t current)
    {
        if(current & 0x40)
        {
            return (previous & 0x40) ? button_action::NONE : button_action::STOP;
        }
        return (current & 0x80) && !(previous & 0x80) ?
            button_action::START : button_action::NONE;
    }

    struct state
    {
        uint64_t received_us = 0;
        float forward = 0.0f;
        float turn = 0.0f;
        bool connected = false;
        bool neutral_seen = false;
        uint8_t buttons = 0;
    };

    bool init();
    void get_state(state &snapshot);
}

#endif
