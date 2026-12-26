#include "hw/motor.h"
#include "servo.h"
#include "hw/gamepad.h"
#include "controller/balance.h"

namespace console { void init(); }

extern "C" void app_init(void)
{
    if(gamepad::init() && motor::init())
    {
#ifdef DIRECT_IQ
        if(!servo::init())
#else
        if(!balance::init())
#endif
        {
            motor::emergency_stop();
            return;
        }
        console::init();
    }
}
