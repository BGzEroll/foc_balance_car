from pathlib import Path
import shutil, sys

p = Path(sys.argv[1]).resolve()
assert p != Path("firmware").resolve()
shutil.copytree("firmware", p, dirs_exist_ok=True)
p = p / "main"


def edit(name, a, b):
    f = p / (name + ".cpp")
    s = f.read_text()
    assert s.count(a) == 1, a
    f.write_text(s.replace(a, b))


def append(name, s):
    with (p / (name + ".cpp")).open("a") as f:
        f.write(s)


edit(
    "motor",
    "namespace motor\n{",
    """namespace motor
{
struct record {unsigned n,bad,skipped,late,over,margin=8000,last,max_delay; float iq,comp;};
record rec[2];
int lo=4000,hi=-4000;
volatile bool collecting=false;
""",
)
edit(
    "motor",
    "++d.cycle;",
    """++d.cycle;
if(collecting && index==0 && d.cycle%10==0){
 unsigned a=phase(0),b=phase(1),c=phase(0);
 int e=int((b+16000-a-(c+8000-a)%8000/2)%8000)-4000;
 if(e<lo)lo=e;
 if(e>hi)hi=e;
}""",
)
edit(
    "motor",
    "out.enabled = output_enabled;",
    """if(collecting && output_enabled){
 auto &r=rec[index];r.n++; if(!raw_ok||!window_a||!window_b||!same_cycle) r.bad++;
}
out.enabled = output_enabled;""",
)
edit(
    "motor",
    "calibration.seen_sequence[index] = sample.sequence;",
    """if(collecting)rec[index].skipped+=sample.sequence-calibration.seen_sequence[index]-1;
calibration.seen_sequence[index] = sample.sequence;""",
)
edit(
    "motor",
    "write_shadow(index, value);",
    """if(collecting && drive[index].queued.sample_us!=drive[index].applied.sample_us)rec[index].over++;
write_shadow(index, value);""",
)
edit(
    "motor",
    "while(phase(index) >= 7600)",
    "if(collecting)rec[index].late++;while(phase(index) >= 7600)",
)
edit(
    "motor",
    "if(end < begin || end > 7840)",
    "if(collecting && period-end<rec[index].margin)rec[index].margin=period-end; if(end < begin || end > 7840)",
)
edit(
    "motor",
    "target_q += compensation;",
    "target_q += compensation;rec[index].iq=iq;rec[index].comp=compensation;",
)
append(
    "motor",
    """
#include <cstdio>
namespace motor{
void report(){
 float dir[2]={};bool ok=get_directions(dir);
 bool low=true;
 for(int i=0;i<2;i++)for(int j=0;j<2;j++){
 mcpwm_gen_force_reg_t f{};f.val=pwm::unit(i)->operators[j].gen_force.val;
 low &= f.gen_cntuforce_upmethod==0 && f.gen_a_cntuforce_mode==1 && (j||f.gen_b_cntuforce_mode==1);
 }
 printf("M %d fault=%d low=%d phase=%d/%d dir=%.0f/%.0f v=%.3f req=%.3f/%.3f iq=%.3f/%.3f comp=%.3f/%.3f\\n",ok,int(pwm::get_fault_code()),low,lo,hi,dir[0],dir[1],adc::voltage(pwm::bus_raw),requests_a[0],requests_a[1],rec[0].iq,rec[1].iq,rec[0].comp,rec[1].comp);
 for(auto r:rec)printf("PWM n=%u bad=%u skipped=%u late=%u over=%u margin=%u\\n",r.n,r.bad,r.skipped,r.late,r.over,r.margin);
}
}
""",
)
edit(
    "balance",
    "namespace balance\n{",
    "namespace balance\n{\nvolatile float pitch,speed; volatile int active; unsigned max_dt;",
)
edit(
    "balance",
    "                const float dt_s =",
    """                pitch=measured.pitch_rad;speed=measured.speed_m_s;active=control.active;
if(dt_us>max_dt)max_dt=dt_us;
                const float dt_s =""",
)
append(
    "gamepad",
    """
namespace gamepad{
void inject(uint8_t key){
 uint8_t buf[16]={};buf[3]=buf[5]=128;buf[13]=key;
 ble_gap_event e{};e.type=BLE_GAP_EVENT_NOTIFY_RX;
 e.notify_rx.om=ble_hs_mbuf_from_flat(buf,16);
 connection_event(&e,nullptr);os_mbuf_free_chain(e.notify_rx.om);
}
}
""",
)
append(
    "main",
    """
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>
#include <unistd.h>
#include <fcntl.h>
namespace gamepad{void inject(uint8_t);}
namespace motor{void report();extern volatile bool collecting;}
namespace balance{extern volatile float pitch,speed;extern volatile int active;extern unsigned max_dt;}
void probe(void*){
 fcntl(0,F_SETFL,O_NONBLOCK);setvbuf(stdout,nullptr,_IONBF,0);
 while(true){
 char c;
 if(read(0,&c,1)==1){
 if(c=='r'){motor::collecting=true;gamepad::inject(128);gamepad::inject(0);}
 if(c=='l'){gamepad::inject(64);gamepad::inject(0);}
 if(c=='x')motor::emergency_stop();
 if(c=='s'){
 constexpr auto caps=MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT;
 printf("S %lld active=%d pitch=%.5f speed=%.5f dt_max=%u free=%u largest=%u\\n",esp_timer_get_time(),balance::active,balance::pitch,balance::speed,balance::max_dt,heap_caps_get_free_size(caps),heap_caps_get_largest_free_block(caps));
 motor::report();
 }
 }
 vTaskDelay(pdMS_TO_TICKS(15));
 }
}
""",
)
edit(
    "main",
    'extern "C" void app_main()',
    '#include "freertos/FreeRTOS.h"\n#include "freertos/task.h"\nvoid probe(void*);\nextern "C" void app_main()',
)
edit(
    "main",
    "        motor::emergency_stop();\n    }",
    '        motor::emergency_stop();\n    }\n xTaskCreatePinnedToCore(probe,"probe",4096,nullptr,2,nullptr,0);',
)


# 插桩完全位于临时树，未动正式 ADC、电流 PI、保护和 LQI 算法。
def replace(n, a, b):
    f = p / (n + ".cpp")
    s = f.read_text()
    assert a in s, a
    f.write_text(s.replace(a, b))


(p / "lab.h").write_text(r"""#pragma once
#include <stdint.h>
namespace lab{
struct Wheel{uint32_t us;float req,dist,comp,ref,iq;};
struct Frame{
 uint32_t seq,us,dt,mode,key;
 float pitch,rate,yaw,yr,x,v,wl,wr,volt,forward,turn;
 Wheel w[2];
};
inline volatile uint32_t seq=0;
inline Frame frames[128];
inline volatile char key='a',cmd=0;
inline volatile bool continuous=false;
inline float forward=0,turn=0;
void sample(Frame f);
}
""")
for name in ["main", "balance", "motor", "gamepad"]:
    file = p / (name + ".cpp")
    file.write_text('#include "lab.h"\n' + file.read_text())
h = p / "motor.h"
h.write_text(h.read_text().replace("right_a);", "right_a, bool driving);"))
edit("motor", "float right_a)\n    {", "float right_a,bool driving)\n    {")
edit(
    "motor",
    "float get_target(uint8_t index)",
    "bool enabled_dob=false; bool active_snapshot[2]{};\nfloat get_target(uint8_t index)",
)
edit(
    "motor",
    "const float value = requests_a[index];",
    "active_snapshot[index]=enabled_dob; const float value=requests_a[index];",
)
edit(
    "motor",
    "requests_a[0] = board",
    "enabled_dob=driving && lab::continuous;requests_a[0] = board",
)
edit("motor", "bool enabled_dob=false; bool active_snapshot[2]{};", "")
edit(
    "motor",
    "namespace motor\n{",
    "namespace motor\n{\nbool enabled_dob=false;bool active_snapshot[2]{}; lab::Wheel wheel[2]{};",
)
edit(
    "motor",
    "const bool zero = target_q == 0.f;",
    "const bool zero = target_q==0.f && !active_snapshot[index];",
)
edit(
    "motor",
    "constexpr float gain = 1.4f;",
    """constexpr float gain=1.4f;
wheel[index]={raw.timestamp_us,requested_q_a,disturbance,compensation,target_q,iq};""",
)
append(
    "motor",
    r"""
namespace lab{
void sample(Frame f){
 portENTER_CRITICAL(&motor::command_lock);
 f.w[0]=motor::wheel[0];f.w[1]=motor::wheel[1];
 portEXIT_CRITICAL(&motor::command_lock);
 f.volt=motor::adc::voltage(motor::pwm::bus_raw);
 f.seq=seq;frames[f.seq%128]=f;
 __atomic_store_n(&seq,f.seq+1,__ATOMIC_RELEASE);
}
}
""",
)
# 同一临界区发布 FOC 快照。判断取自被采纳的同一笔请求，禁止撤销时注入。
edit(
    "motor",
    "wheel[index]={raw.timestamp_us,requested_q_a,disturbance,compensation,target_q,iq};",
    """portENTER_CRITICAL(&command_lock);
wheel[index]={raw.timestamp_us,requested_q_a,disturbance,compensation,target_q,iq};
portEXIT_CRITICAL(&command_lock);""",
)
edit("motor", "portMUX_TYPE command_lock = portMUX_INITIALIZER_UNLOCKED;", "")
edit(
    "motor",
    "bool enabled_dob=false;",
    "portMUX_TYPE command_lock=portMUX_INITIALIZER_UNLOCKED;bool enabled_dob=false;",
)
edit(
    "balance",
    "bool send_current(session& control, const output& command)",
    "bool send_current(session& control, const output& command,bool driving=true)",
)
edit(
    "balance",
    "command.current_a[0], command.current_a[1]);",
    "command.current_a[0], command.current_a[1],driving);",
)
replace(
    "balance",
    "send_current(control, output{})",
    "send_current(control, output{},false)",
)
edit(
    "balance",
    "                const float dt_s =",
    r"""                static char op=0;static uint32_t tick=0;static float start_x=0;
 char input=__atomic_exchange_n(&lab::cmd,0,__ATOMIC_ACQ_REL);
 if(input){op=input;tick=0;start_x=measured.wheel_position_m;}
 if(request==action::stop || start_requested)op=0;
 lab::forward=0;lab::turn=0;
 if(op=='m' && control.active){
 if(tick>=200 && tick<420)lab::forward=.065f;
 if(tick>=510 && tick<730)lab::forward=-.065f;
 if(tick>=820 && tick<940)lab::forward=((tick-820)/30%2?-.048f:.048f);
 if(tick>=1000 && tick<1100)lab::turn=tick<1050?.28f:-.28f;
 if(tick>=1300)op=0;
 }else if(control.active && (op=='+'||op=='-')){
 if(tick<220)lab::forward=op=='+'?.15f:-.15f;else op=0;
 }
 lab::sample({0,uint32_t(now_us),uint32_t(dt_us),uint32_t(control.recovering?1:control.active?2:op?3:0),uint32_t(op),
 measured.pitch_rad,measured.pitch_rate_rad_s,measured.yaw_rad,measured.yaw_rate_rad_s,
 measured.wheel_position_m,measured.speed_m_s,wheel_speed_rad_s[0],wheel_speed_rad_s[1],0,lab::forward,lab::turn,{}});
 const unsigned k=tick++;
 if(!control.active&&!control.recovering && op){
 output u{};
 if(op=='z'){
 // 独立零值试验，末段明确撤销，不改变正常控制律。
 int j=k%80;
 float a=k<160?.05f:.10f;
 float q=(k/80)%2?-a:a;
 u.current_a[0]=j<18?q:0;
 u.current_a[1]=j<30?q:0;
 if(k>=320)op=0;
 }else{
 float steer=op=='<'?-1.5f:op=='>'?1.5f:op=='j'?-.95f:0;
 float amp=op=='j'?-2.f:op=='f'?1.25f:op=='b'?-1.25f:0.f;
 if((!amp&&!steer)||k>=42||fabsf(measured.pitch_rad)<.5f||fabsf(measured.wheel_position_m-start_x)>.12f)op=0;
 if(op){u.current_a[0]=amp-steer;u.current_a[1]=amp+steer;}
 }
 send_current(control,u,op=='z');continue;
 }
                const float dt_s =""",
)
edit(
    "balance",
    "                    gamepad::get_state(pad);",
    """                    gamepad::get_state(pad);
 if(!pad.connected){pad={now_us,lab::forward/manual_speed_m_s,lab::turn/manual_yaw_rate_rad_s,true,true,0};}""",
)
edit(
    "main",
    "    while(true){" if False else " while(true){",
    """ unsigned tail=0;
 while(true){
 unsigned top=__atomic_load_n(&lab::seq,__ATOMIC_ACQUIRE);
 while(tail!=top){
 auto f=lab::frames[tail++%128];
 static const char digits[]="0123456789abcdef";
 char buf[sizeof(f)*2+2];buf[0]='@';
 for(unsigned i=0;i<sizeof(f);++i){auto c=reinterpret_cast<unsigned char*>(&f)[i];buf[1+2*i]=digits[c>>4];buf[2+2*i]=digits[c&15];}
 buf[sizeof(buf)-1]='\\n';write(1,buf,sizeof(buf));
 }""",
)
edit(
    "main",
    " if(c=='r')",
    """ if(c=='a'||c=='c'){lab::continuous=c=='c';printf("GROUP %c\\n",c);}
 if(strchr("zjm+-bf<>",c))__atomic_store_n(&lab::cmd,c,__ATOMIC_RELEASE);
 if(c=='r')""",
)
edit("main", "#include <cstdio>", "#include <cstdio>\n#include <cstring>")
edit("main", "pdMS_TO_TICKS(15)", "pdMS_TO_TICKS(3)")
