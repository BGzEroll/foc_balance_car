#include "quaternion.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
static void near(float a,float b,float tolerance=2e-4f) {assert(std::fabs(a-b)<tolerance);}
int main() {
    uint8_t raw[16]={0x40};float q[4],norm;
    assert(dmp::decode(raw,q,norm));near(q[0],1);near(norm,1);
    raw[0]=0xc0;assert(dmp::decode(raw,q,norm));near(q[0],-1);
    raw[0]=0;assert(!dmp::decode(raw,q,norm));
    const float identity[4]={1,0,0,0};float rate[3],angles[3];
    for(int axis=0;axis<3;axis++) for(float sign:{-1.f,1.f}) {
        float rotation[4]={std::cos(.01f),0,0,0};rotation[axis+1]=sign*std::sin(.01f);
        dmp::body_rate(identity,rotation,.005f,rate);
        for(int i=0;i<3;i++) near(rate[i],i==axis?sign*4:0);
        dmp::euler(rotation,angles);near(angles[axis],sign*.02f);
        for(float &x:rotation)x=-x;
        dmp::body_rate(identity,rotation,.010f,rate);near(rate[axis],sign*2);
    }
    // Start at 90 degrees about world Z, then rotate about the body's X.
    const float c=std::sqrt(.5f),p[4]={c,0,0,c};
    float next[4]={c*std::cos(.01f),c*std::sin(.01f),c*std::sin(.01f),c*std::cos(.01f)};
    dmp::body_rate(p,next,.005f,rate);near(rate[0],4);near(rate[1],0);near(rate[2],0);
    for(float &x:next)x=-x;
    dmp::body_rate(next,next,.005f,rate);for(float x:rate)near(x,0);
    puts("quaternion decode, axes, body frame, antipodal and skipped-sample checks passed");
}
