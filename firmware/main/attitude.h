#pragma once
#include "sensor.h"

namespace attitude
{
    void reset();
    bool update(sensor::imu_data& imu, const float wheel_angle_rad[2], bool grounded);
} // namespace attitude
