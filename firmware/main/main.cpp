#include "balance.h"
#include "gamepad.h"
#include "motor.h"

extern "C" void app_main()
{
    if(!gamepad::init() || !motor::init())
    {
        return;
    }
    if(!balance::init())
    {
        motor::emergency_stop();
    }
}
