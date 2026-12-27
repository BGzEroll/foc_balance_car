"""在 instrument.py 已生成的临时副本内添加旁路、单独接管和直接起立入口。"""

import shutil
import sys
from pathlib import Path

p = Path(sys.argv[1]).resolve() / "main"
assert (p / "lab.h").exists()
shutil.copyfile(Path(__file__).with_name("policy.h"), p / "policy.h")


def edit(name, old, new):
    f = p / name
    s = f.read_text()
    assert s.count(old) == 1, old
    f.write_text(s.replace(old, new))


edit(
    "lab.h",
    " Wheel w[2];",
    """ Wheel w[2];
 uint32_t owner=0,infer=0,total=0;
 float action[2]{},roll=0,roll_rate=0;""",
)
edit(
    "lab.h",
    "void sample(Frame f);",
    """void snapshot(Frame& f);
inline volatile bool transfer=false,unified=false;
inline void publish(Frame& f,uint32_t start){
 f.total=uint32_t(esp_timer_get_time())-start;
 f.seq=seq;frames[seq%128]=f;__atomic_store_n(&seq,f.seq+1,__ATOMIC_RELEASE);
}""",
)
edit("lab.h", "#pragma once", '#pragma once\n#include "esp_timer.h"')
edit("motor.cpp", "void sample(Frame f)", "void snapshot(Frame& f)")
edit(
    "motor.cpp",
    " f.seq=seq;frames[f.seq%128]=f;\n __atomic_store_n(&seq,f.seq+1,__ATOMIC_RELEASE);",
    "",
)
edit(
    "main.cpp",
    '#include "lab.h"',
    '#include "lab.h"\n#include "policy.h"\n#include "weights.h"\n#include "vectors.h"',
)
edit(
    "main.cpp",
    " if(c=='a'||c=='c')",
    """ if(c=='v'){
 for(int i=0;i<96;i++){float a[2];policy::act(policy::weights,19,24,true,false,vectors[i],a);
 printf("VECTOR %d %.9g %.9g\\n",i,a[0],a[1]);if(i%8==7)vTaskDelay(1);}
 }
 if(c=='t' && balance::active)lab::transfer=true;
 if(c=='u' && !balance::active){lab::unified=true;motor::collecting=true;gamepad::inject(128);gamepad::inject(0);}
 if(c=='s')printf("STACK %u %u\\n",unsigned(uxTaskGetStackHighWaterMark(xTaskGetHandle("balance_control"))),unsigned(uxTaskGetStackHighWaterMark(xTaskGetHandle("motor_control"))));
 if(c=='a')""",
)
edit(
    "balance.cpp",
    '#include "lab.h"',
    '#include "lab.h"\n#include "policy.h"\n#include "weights.h"',
)
edit(
    "balance.cpp",
    "                sensor::wait_for_imu();",
    """                sensor::wait_for_imu();
 const uint32_t began=esp_timer_get_time();
 static uint32_t owner=0;
 static policy::memory memory{};""",
)
edit(
    "balance.cpp",
    "                if(request == action::stop)",
    """                if(request==action::stop){
    owner=0;memory={};lab::transfer=false;lab::unified=false;
 }
                if(request == action::stop)""",
)
edit(
    "balance.cpp",
    "                        control.recovering = true;",
    """                        control.recovering = true;
 owner=lab::unified?2:0;lab::unified=false;memory={};""",
)
edit("balance.cpp", " lab::sample({0,", " lab::Frame frame={0,")
edit(
    "balance.cpp",
    "lab::turn,{}});",
    """lab::turn,{}};
 lab::snapshot(frame);
 if(!control.recovering&&!control.active){owner=0;memory={};lab::transfer=false;}
 if(lab::transfer&&control.active){owner=1;memory={};lab::transfer=false;}
 frame.owner=owner;
 // 索引 0 对应左轮。将实测 q 轴反馈转换到车体前进坐标。
 if(control.active||control.recovering){
    gamepad::state live{};gamepad::get_state(live);
    if(live.connected){
       bool fresh_input=live.neutral_seen && fresh(live.received_us,now_us,gamepad_timeout_us);
       frame.forward=fresh_input?live.forward*manual_speed_m_s:0.f;
       frame.turn=fresh_input?live.turn*manual_yaw_rate_rad_s:0.f;
    }
    uint32_t tin=esp_timer_get_time();
    frame.roll=sensors.imu.angle[1];frame.roll_rate=sensors.imu.gyro[1];
    policy::state s{frame.pitch,frame.rate,frame.roll,frame.roll_rate,frame.yaw,frame.yr,frame.x,frame.v,frame.wl,frame.wr,
        -frame.w[0].iq,frame.w[1].iq,-frame.w[0].dist,frame.w[1].dist,frame.volt};
    if(memory.initialized){memory.last[0]=-frame.w[0].req;memory.last[1]=frame.w[1].req;}
    float x[19];memory.observe(s,frame.forward,frame.turn,19,x);
    policy::act(policy::weights,19,24,true,false,x,frame.action);
    frame.infer=uint32_t(esp_timer_get_time())-tin;
 }
""",
)
edit(
    "balance.cpp",
    "send_current(control,u,op=='z');continue;",
    "send_current(control,u,op=='z');lab::publish(frame,began);continue;",
)
edit(
    "balance.cpp",
    "                if(control.recovering && !control.stopped)",
    """                if(owner&&control.output_enabled&&!control.stopped){
   if(control.recovering){
     if(!control.recovery_start_us){control.recovery_start_us=now_us;control.recovery_start_pitch=fabsf(measured.pitch_rad);}
     uint64_t elapsed=now_us-control.recovery_start_us;
     float tilt=fabsf(measured.pitch_rad);
     if(tilt<.21f&&fabsf(measured.pitch_rate_rad_s)<3.5f){control.recovering=false;control.active=true;}
     else if(tilt>1.25f||elapsed>1100000||(elapsed>450000&&tilt>control.recovery_start_pitch-.10f)){
         standby(control);control.output_enabled=false;
     }
   }
   if(control.active&&upright_cos<cosf(max_tilt_rad)){standby(control);}
   if(control.active||control.recovering){
      output u{{frame.action[0],frame.action[1]}};
      if(send_current(control,u)){control.held_command=u;control.last_control_us=now_us;}
   }
   lab::publish(frame,began);
   continue;
 }
                if(control.recovering && !control.stopped)""",
)
edit(
    "balance.cpp",
    "            }\n        }\n    } // namespace\n\n    /**\n     * @brief 在 Core 0 创建",
    """                lab::publish(frame,began);
            }
        }
    } // namespace

    /**
     * @brief 在 Core 0 创建""",
)
# 低优先级导出。减少 USB/IP 数据量，主机校验每个完整帧。
f = p / "main.cpp"
s = f.read_text()
s = (
    s[: s.index(" static const char digits")]
    + r"""
 static const char alphabet[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
 uint8_t packet[144];static_assert(sizeof(f)==140);
 memcpy(packet,&f,140);
 uint32_t crc=esp_rom_crc32_le(0,packet,140);
 memcpy(packet+140,&crc,4);
 char buf[194];buf[0]='$';
 for(unsigned i=0,j=1;i<144;i+=3){
    uint32_t v=(packet[i]<<16)|(packet[i+1]<<8)|packet[i+2];
    buf[j++]=alphabet[v>>18];buf[j++]=alphabet[(v>>12)&63];buf[j++]=alphabet[(v>>6)&63];buf[j++]=alphabet[v&63];
 }
 buf[193]='\n';write(1,buf,sizeof(buf));
"""
    + s[s.index(" }\n char c;") :]
)
f.write_text('#include "esp_rom_crc.h"\n' + s)
