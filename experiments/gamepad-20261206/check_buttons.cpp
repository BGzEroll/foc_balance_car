#include "hw/gamepad.h"
#include <cassert>

int main()
{
    using gamepad::button_action;
    using gamepad::shoulder_action;
    // A released shoulder button does nothing; held RB cannot retrigger startup.
    assert(shoulder_action(0, 0x80) == button_action::START);
    assert(shoulder_action(0x80, 0x80) == button_action::NONE);
    assert(shoulder_action(0x80, 0) == button_action::NONE);
    assert(shoulder_action(0, 0x40) == button_action::STOP);
    // LB wins simultaneous presses and blocks RB while held.
    assert(shoulder_action(0, 0xc0) == button_action::STOP);
    assert(shoulder_action(0x40, 0xc0) == button_action::NONE);
    assert(shoulder_action(0xc0, 0x80) == button_action::NONE);
    assert(shoulder_action(0x80, 0xc0) == button_action::STOP);
    // Face buttons cannot start or stop the motors.
    assert(shoulder_action(0, 0x1b) == button_action::NONE);
}
