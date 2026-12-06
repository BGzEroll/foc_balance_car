#include "controller/balance.h"
#include "test_plant.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>
void run(double gain,unsigned imu_delay,double tilt) {
    balance::gains tuning;balance::state state;balance::limits limit;balance::reference target;
    std::array<double,6> x={0,0,tilt,0,0,0};
    std::array<double,4> held={tilt,0,0,0}, history[5]={held,held,held,held,held};
    double previous[2]={},peak=0;
    for(unsigned k=0;k<30000;++k) {
        if(k%5==0)held=imu_delay ? history[imu_delay-1] : std::array<double,4>{x[2],x[3],x[4],x[5]};
        balance::observation m;
        m.wheel_position_m=x[0]+.0325*(held[0]-x[2]);
        m.speed_m_s=x[1]+.0325*(held[1]-x[3]);
        m.pitch_rad=held[0]+tuning.pitch_trim_rad;m.pitch_rate_rad_s=held[1];
        m.yaw_rad=held[2];m.yaw_rate_rad_s=held[3];
        target.position_m=k>=2000?.04f:0;target.yaw_rad=k>=2000?.2f:0;
        const auto out=balance::update(m,target,limit,state,.001f,tuning);
        for(float v:out.current_A){assert(std::isfinite(v));assert(std::abs(v)<=4.00001);peak=std::fmax(peak,std::abs(v));}
        const double u[2]={out.current_A[0]+out.current_A[1],out.current_A[1]-out.current_A[0]};
        std::array<double,6> next={};
        for(unsigned i=0;i<6;++i) {
            for(unsigned j=0;j<6;++j)next[i]+=plant_a[i][j]*x[j];
            for(unsigned j=0;j<2;++j)next[i]+=plant_b[i][j]*(gain*previous[j]+(k>5000?(j==0?.15:.05):0));
        }
        for(unsigned i=4;i>0;--i)history[i]=history[i-1];
        history[0]={x[2],x[3],x[4],x[5]};x=next;
        previous[0]=u[0];previous[1]=u[1];assert(std::abs(x[2])<.6);
    }
    std::printf("gain=%.1f imu_delay_ms=%u tilt=%.2f x=%.5f v=%.5f pitch=%.5f yaw=%.5f peak_A=%.3f\n",gain,imu_delay,tilt,x[0],x[1],x[2],x[4],peak);
    assert(std::abs(x[0]-.04)<.003 && std::abs(x[1])<.003 && std::abs(x[2])<.003 && std::abs(x[4]-.2)<.01);
}
int main() {
    for(double gain:{.6,1.,1.4})for(unsigned delay:{0U,2U,5U})for(double tilt:{-.1,.1})run(gain,delay,tilt);
    puts("1 kHz controller / 200 Hz held IMU / delayed-actuator model checks passed");
}
