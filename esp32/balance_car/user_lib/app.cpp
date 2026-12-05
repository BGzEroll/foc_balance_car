#include "hw/motor.h"
#include "hw/gamepad.h"
#include "controller/balance.h"

namespace console { void init(); }

extern "C" void app_init(void)
{
    if(gamepad::init() && motor::init())
    {
        if(!balance::init())
        {
            motor::emergency_stop();
            return;
        }
        console::init();
    }
}
