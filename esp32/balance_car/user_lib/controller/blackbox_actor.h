#pragma once
#include "actor_params.h"
#include "balance.h"
#include <algorithm>
#include <cmath>

namespace balance::blackbox
{
    static_assert(ACTOR_HISTORY==0 && ACTOR_INPUTS==16);
    struct State {
        bool started=false;
        float origin=0, goal=0, yaw=0;
        float previous[2]{};
    };
    inline void dense(const float* x,const float* w,const float* bias,float* z,
                      int columns,int rows,bool hidden)
    {
        for(int i=0;i<rows;++i) {
            float sum=bias[i];
            for(int k=0;k<columns;++k)sum+=x[k]*w[k];
            z[i]=hidden ? std::max(0.f,sum) : tanhf(sum);
            w+=columns;
        }
    }
    inline output run(State &s,const observation &m,const reference &command,float dt,
                      bool manual,const float wheel[2],const float iq[2],
                      float roll,float roll_rate,float voltage)
    {
        if (!s.started) {
            s.origin=m.wheel_position_m;
            s.goal=s.origin;
            s.yaw=m.yaw_rad;
            s.started=true;
        }
        // Task-level position/heading requests. No error integration or compensation.
        if (manual) {
            s.goal+=dt*command.speed_m_s;
            s.yaw+=dt*command.yaw_rate_rad_s;
        } else {
            s.goal=s.origin+command.position_m;
            s.yaw=command.yaw_rad;
        }
        const float dy=s.yaw-m.yaw_rad;
        float x[16]={(s.goal-m.wheel_position_m)/.12f,m.speed_m_s/.30f,m.pitch_rad/.16f,
            m.pitch_rate_rad_s/2.f,atan2f(sinf(dy),cosf(dy))/.65f,m.yaw_rate_rad_s/1.6f,
            roll/.20f,roll_rate/2.f,(wheel[1]-wheel[0])*.0325f/1.5f,iq[0]/4.f,iq[1]/4.f,
            command.speed_m_s/.35f,command.yaw_rate_rad_s/1.7f,(voltage-7.5f)/1.5f,
            s.previous[0],s.previous[1]};
        for (float &v:x) v=std::clamp(v,-6.f,6.f);
        float a[ACTOR_WIDTH],b[ACTOR_WIDTH];
        dense(x,w0,b0,a,16,ACTOR_WIDTH,true);
        dense(a,w1,b1,b,ACTOR_WIDTH,ACTOR_WIDTH,true);
        dense(b,w2,b2,s.previous,ACTOR_WIDTH,2,false);
        output o{};
        o.current_A[0]=s.previous[0]*4.f;
        o.current_A[1]=s.previous[1]*4.f;
        o.target_speed_m_s=command.speed_m_s;
        return o;
    }
}
