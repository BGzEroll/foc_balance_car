#pragma once
#include "esp_timer.h"
#include <cstdio>
#include <cstdlib>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
// 仅台架编译。各轮缓冲由 Core 1 填写，停激励后由 Core 0 整段发出。
#include "hw/dob.h"
#include <cstdint>
#include "esp_rom_serial_output.h"
#include "esp_rom_crc.h"
#include "esp_app_desc.h"

namespace low
{
    // 车体坐标。角度保留传感器原码，解包后再乘输出的方向。
    struct Frame
    {
        uint32_t us,seq;
        uint16_t raw,age,a,b,bus,phase,duty_a,duty_b;
        int16_t req,dist,comp,ref,iq,id,vd,vq;
        float speed;
    };
    struct Encoder
    {
        uint32_t us;
        uint16_t raw,age;
        float input,speed,dist;
    };
    struct Record
    {
        unsigned n=0,seen=0;
        float dist=0,comp=0,ref=0;
        uint32_t seq=0,last_iq=0;
    };
    inline Record rec[2];
    inline unsigned kind, stride, active=0, capacity, origin;
    inline uint8_t *memory=nullptr;
    inline unsigned encoder_side;
    inline int direction[2];
    inline bool take(unsigned i)
    {
        auto &r=rec[i];
        return r.seen++%stride==0 && r.n<capacity;
    }
    inline void encoder(unsigned i,uint32_t us,unsigned raw,float input,float vel,float dist)
    {
        if(active!=2 || i!=encoder_side || !take(i))return;
        auto &r=rec[i];
        reinterpret_cast<Encoder*>(memory)[r.n++]={us-origin,uint16_t(raw),uint16_t(us-r.last_iq),input,vel,dist};
    }
    template<class S,class E,class C>
    inline void sample(unsigned i,const S &s,const E &e,const C &c,float request,float vd,float vq)
    {
        auto &r=rec[i];
        if(active!=1 || !take(i))return;
        const float sign=i?1.f:-1.f;
        auto &row=reinterpret_cast<Frame*>(memory)[i*capacity+r.n++];
        row={s.timestamp_us-origin,r.seq,uint16_t(e.single_turn_rad*651.8986469f+.5f),
             uint16_t(s.timestamp_us-e.timestamp_us),uint16_t(s.raw_a),uint16_t(s.raw_b),
             uint16_t(s.raw_bus),uint16_t(s.a_start),uint16_t(s.duty_a),uint16_t(s.duty_b),
             int16_t(sign*request*1000),int16_t(sign*r.dist*1000),int16_t(sign*r.comp*1000),
             int16_t(sign*r.ref*1000),int16_t(sign*c.iq_A*1000),int16_t(c.id_A*1000),
             int16_t(vd*1000),int16_t(sign*vq*1000),sign*c.encoder_direction*e.speed_rad_s};
    }
    inline void dump(const void *ptr,unsigned length)
    {
        const auto *p=static_cast<const uint8_t*>(ptr);
        printf("BLOB %u %08lx\n",length,(unsigned long)esp_rom_crc32_le(0,p,length));
        for(unsigned i=0;i<length;++i){
            esp_rom_output_tx_one_char(p[i]);
            if((i&2047)==2047)vTaskDelay(1);
        }
    }
    inline bool prepare(unsigned ms,unsigned every,unsigned type,unsigned side)
    {
        if(!every)return true;
        stride=every;
        kind=type;
        encoder_side=side;
        capacity=type==2?5800:(ms*10+100)/every+8;
        unsigned size=type==2?capacity*sizeof(Encoder):capacity*2*sizeof(Frame);
        memory=static_cast<uint8_t*>(malloc(size));
        if(!memory)return false;
        for(auto &r:rec)r.seen=r.n=0;
        origin=esp_timer_get_time();
        __atomic_store_n(&active,type,__ATOMIC_RELEASE);
        return true;
    }
    inline void finish()
    {
        if(!memory)return;
        __atomic_store_n(&active,0U,__ATOMIC_RELEASE);
        vTaskDelay(2);
    }
    inline void fetch(){
        printf("CAP %u %u %u %u %u %u %u %d %d\n",origin,kind,stride,rec[0].seen,rec[1].seen,rec[0].n,rec[1].n,direction[0],direction[1]);
        if(kind==2)dump(memory,rec[encoder_side].n*sizeof(Encoder));
        else for(unsigned i=0;i<2;++i)dump(memory+i*capacity*sizeof(Frame),rec[i].n*sizeof(Frame));
        puts("FETCHED");
    }
}
