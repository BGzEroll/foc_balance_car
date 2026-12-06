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

inline void body_rate(const float (&previous)[4], const float (&q)[4],
                      float seconds, float (&out)[3]) {
    // conjugate(previous) * q; q and -q describe the same orientation.
    const float w=previous[0]*q[0]+previous[1]*q[1]+previous[2]*q[2]+previous[3]*q[3];
    const float v[3]={previous[0]*q[1]-previous[1]*q[0]-previous[2]*q[3]+previous[3]*q[2],
                      previous[0]*q[2]+previous[1]*q[3]-previous[2]*q[0]-previous[3]*q[1],
                      previous[0]*q[3]-previous[1]*q[2]+previous[2]*q[1]-previous[3]*q[0]};
    const float length=std::sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
    const float scale=(w<0?-1.f:1.f)*(length>1.e-7f ?
        2*std::atan2(length,std::fabs(w))/length : 2.f)/seconds;
    for(unsigned i=0;i<3;++i) out[i]=v[i]*scale;
}
}
