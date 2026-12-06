#include "hw/motor_observer.h"
#include <cassert>
#include <cstdio>

int main()
{
    motor_observer::state o{};
    constexpr float dt=.00015f, b=440.f;
    float angle=0,velocity=0,previous=0;
    float error2=0, disturbance_sum=0;unsigned n=0;
    // A known acceleration and a constant unmodelled load, sampled with AS5600 quantization.
    for(unsigned i=0;i<20000;++i) {
        const float iq=i<5000?.02f:i<10000?-.02f:0;
        const float acc=b*iq+1.f;
        angle+=(velocity+.5f*acc*dt)*dt;velocity+=acc*dt;
        const float quantized=roundf(angle/0.00153398079f)*0.00153398079f;
        const float bw=o.tracking_bandwidth_rad_s();
        assert(bw>=219.9f && bw<=345.6f);
        o.update(quantized-previous,dt,b*iq,bw);previous=quantized;
        assert(isfinite(o.speed_rad_s) && isfinite(o.disturbance_rad_s2));
        if(i>15000) {error2+=(o.speed_rad_s-velocity)*(o.speed_rad_s-velocity);disturbance_sum+=o.disturbance_rad_s2;++n;}
    }
    const float rms=sqrtf(error2/n);
    printf("Quantized load-tracking velocity RMSE: %.6f rad/s; mean disturbance %.6f rad/s2\n",rms,disturbance_sum/n);
    assert(rms<.05f);
    assert(fabsf(disturbance_sum/n-1.f)<.1f);
}
