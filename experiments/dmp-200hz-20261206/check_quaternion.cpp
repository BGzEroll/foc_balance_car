#include "../../esp32/balance_car/user_lib/hw/dmp/quaternion.h"
#include <cassert>
#include <cstdio>
int main() {
    uint8_t raw[16]={0x40};float q[4],norm;
    assert(dmp::decode(raw,q,norm));assert(q[0]==1 && norm==1);
    raw[0]=0;assert(!dmp::decode(raw,q,norm));
    float angle[3];const float tilted[4]={std::sqrt(.5f),std::sqrt(.5f),0,0};
    dmp::euler(tilted,angle);assert(std::fabs(angle[0]-1.5707963268f)<1e-5f);
    // +100, -100 and zero deg/s, including big-endian signed decoding.
    const uint8_t gyro[6]={0x06,0x68,0xf9,0x98,0,0};float rate[3];
    dmp::calibrated_gyro(gyro,rate);
    assert(std::fabs(rate[0]-1.745329252f)<1e-5f);
    assert(std::fabs(rate[1]+1.745329252f)<1e-5f);assert(rate[2]==0);
    puts("DMP quaternion and calibrated gyro decoding passed");
}
