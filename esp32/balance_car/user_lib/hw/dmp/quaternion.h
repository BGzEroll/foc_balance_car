#pragma once
#include <cmath>
#include <cstdint>

namespace dmp {
// DMP FIFO: four signed big-endian Q30 components, body-to-world Hamilton quaternion.
inline bool decode(const uint8_t *bytes, float (&q)[4], float &norm) {
    float squared = 0;
    for(unsigned i=0;i<4;++i) {
        const uint8_t *p=bytes+4*i;
        const int32_t raw=int32_t(uint32_t(p[0])<<24 | uint32_t(p[1])<<16 |
                                  uint32_t(p[2])<<8 | p[3]);
        q[i]=float(raw)*(1.0f/1073741824.0f);
        squared+=q[i]*q[i];
    }
    norm=std::sqrt(squared);
    if(!(norm>.9f && norm<1.1f)) return false;
    for(float &v:q) v/=norm;
    return true;
}

inline void euler(const float (&q)[4], float (&out)[3]) {
    out[0]=std::atan2(2*(q[0]*q[1]+q[2]*q[3]),1-2*(q[1]*q[1]+q[2]*q[2]));
    out[1]=std::asin(std::fmax(-1.f,std::fmin(1.f,2*(q[0]*q[2]-q[3]*q[1]))));
    out[2]=std::atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
}

inline void calibrated_gyro(const uint8_t *bytes, float (&out)[3]) {
    // DMP calibrated gyro retains the +/-2000 deg/s register scale (16.4 LSB/dps).
    constexpr float scale=0.01745329251994329577f/16.4f;
    for(unsigned i=0;i<3;++i) {
        const int16_t raw=int16_t(uint16_t(bytes[2*i])<<8 | bytes[2*i+1]);
        out[i]=raw*scale;
    }
}
}
