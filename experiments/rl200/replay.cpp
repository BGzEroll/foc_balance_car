#include "balance.h"
#include "motor.h"
#include "gamepad.h"
#include "attitude.h"
#include <math.h>
#include <cassert>
#include <cstdio>
#include <cstdlib>
#define ESP_LOGI(...)
namespace board
{
    constexpr float wheel_radius_m = 0.0325f;
}
uint64_t now;
float pitch, rate, speed, stick, left, right;
uint64_t esp_timer_get_time()
{
    return now;
}
namespace motor
{
    bool get_directions(float (&d)[2])
    {
        d[0] = d[1] = 1;
        return true;
    }
    bool set_iq(float l, float r)
    {
        left = l;
        right = r;
        return true;
    }
    void emergency_stop()
    {
        abort();
    }
} // namespace motor
namespace gamepad
{
    void get_state(state& p)
    {
        p = {now, stick, 0, true, true, 0};
    }
} // namespace gamepad
namespace sensor
{
    void wait_for_imu()
    {
        now += 5000;
    }
    bool get_package(package& s)
    {
        s.imu.timestamp_us = s.left_encoder.timestamp_us = s.right_encoder.timestamp_us = now;
        s.imu.angle[0] = -pitch;
        s.imu.gyro[0] = -rate;
        s.left_encoder.speed_rad_s = s.right_encoder.speed_rad_s = speed / board::wheel_radius_m - rate;
        return true;
    }
} // namespace sensor
namespace attitude
{
    void reset() {}
    bool update(sensor::imu_data&, const float*, bool)
    {
        return true;
    }
} // namespace attitude
// INSERT
int main(int, char** argv)
{
    for(int cycle = 0; cycle < 3; ++cycle)
    {
        balance::start();
        pitch = -.96f;
        rate = speed = stick = 0;
        balance::tick();
        pitch = -.20879f;
        rate = 1.8737f;
        speed = -.54026f;
        balance::tick();
        const float expected = cycle && argv[1][0] == 'o' ? -1.2042f : -1.6362f;
        printf("%d %.7f %.7f\n", cycle + 1, left, right);
        assert(fabs(left - expected) < .0001 && fabs(right - expected) < .0001);
        pitch = rate = speed = 0;
        balance::tick();
        stick = 1;
        balance::tick();
        balance::session c{};
        gamepad::state pad{now, 1, 0, true, true, 0};
        balance::update_reference(c, {}, pad, now, .005f);
        assert(c.manual_control && c.target.speed_m_s == .9f);
        stick = 0;
        balance::stop();
        for(int k = 0; k < 60; k++)
        {
            balance::tick();
            assert(!left && !right);
        }
    }
}
