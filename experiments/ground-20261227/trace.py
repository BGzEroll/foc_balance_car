"""给导出的源码树加地面采集点。禁止对工作区原文件运行。"""

import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve() / "esp32/balance_car/user_lib"
assert root != Path(__file__).resolve().parents[2] / "esp32/balance_car/user_lib"


def edit(name, before, after):
    p = root / name
    src = p.read_text()
    assert src.count(before) == 1, (name, before)
    p.write_text(src.replace(before, after))


# 只恢复已有直方图，保留正式版调制、PI、DOB 与上层任务。
p = root / "timing.h"
s = p.read_text()
s = (
    s[: s.index("#ifdef FOC_BENCH\n    inline uint32_t enabled")]
    + """
    inline uint32_t enabled = 0;
    inline bool measuring() { return __atomic_load_n(&enabled, __ATOMIC_ACQUIRE); }
    struct Ground {
        unsigned prev[2], jump[2], max_jump[2], sat;
        float min_bus = 20, max_mod2, peak;
    };
    inline Ground ground[2];
"""
    + s[s.index("    inline void __attribute__((always_inline)) record") :]
)
p.write_text(s.replace("#ifndef FOC_BENCH\n        return;\n#endif", ""))
edit(
    "hw/motor.h",
    "float electrical_angle_rad",
    "float comp, ref;\n        float electrical_angle_rad",
)
edit(
    "hw/motor.cpp",
    "target_q += compensation;",
    """target_q += compensation;
            info.comp = compensation;""",
)
edit(
    "hw/motor.cpp",
    "const float error_d = target_d - id;",
    """info.ref = target_q;
            const float error_d = target_d - id;""",
)
edit(
    "hw/motor.cpp",
    "if(magnitude_squared > limit * limit)",
    """if(timing::measuring()) {
                auto &g=timing::ground[index];
                g.min_bus=fminf(g.min_bus,bus);
                g.peak=fmaxf(g.peak,fabsf(iq));
                g.max_mod2=fmaxf(g.max_mod2,magnitude_squared/(bus*bus));
                g.sat += magnitude_squared > limit*limit;
                for(int j=0;j<2;j++){
                    unsigned code=j ? raw.raw_b : raw.raw_a;
                    unsigned diff=abs(int(code)-int(g.prev[j]));
                    if(g.prev[j] && diff>=50){
                        ++g.jump[j];
                        if(diff>g.max_jump[j])g.max_jump[j]=diff;
                    }
                    g.prev[j]=code;
                }
            }
            if(magnitude_squared > limit * limit)""",
)
edit(
    "hw/motor.cpp",
    "                    process_sample(index, sample, encoder);",
    """                    timing::record(timing::AGE_L+index,uint32_t(sample_now_us-encoder.timestamp_us));
                    process_sample(index, sample, encoder);
                    timing::record(timing::EXEC_L+index, uint32_t(esp_timer_get_time()-sample_now_us));""",
)
# 记录前两秒完整控制周期，FOC 快照取自本次控制计算前，包含上一指令。
edit(
    "controller/balance.cpp",
    "                publish_status(control, measured, command, now_us,\n                    sensors.",
    """                if(timing::measuring() && timing::used<400){
                    auto &r=timing::rows[timing::used++];
                    r={uint32_t(now_us),uint32_t(dt_us),calculate_us,control.recovering?1:control.active?2:0,
                       measured.pitch_rad, measured.pitch_rate_rad_s, measured.speed_m_s, measured.wheel_position_m,
                       command.current_A[0],command.current_A[1],foc.current[0],foc.current[1],foc.bus_voltage_V};
                }
                publish_status(control, measured, command, now_us,
                    sensors.""",
)
edit(
    "timing.h",
    "#include <cstdint>",
    '''#include <cstdint>
#include "hw/motor.h"''',
)
edit(
    "timing.h",
    "    inline Ground ground[2];",
    """    inline Ground ground[2];
    struct Row {
        unsigned us,dt,cost;
        int state;
        float pitch,rate,speed,position,left,right;
        motor::current_info l,r;
        float bus;
    };
    inline Row rows[400];
    inline unsigned used;""",
)
report = (root / "dynamic_test.h").read_text()
report = report[
    report.index("    inline unsigned quantile") : report.index(
        "    inline bool receive"
    )
]
edit(
    "console.cpp",
    "namespace console\n{",
    """#include "timing.h"
namespace console
{
"""
    + report,
)
edit(
    "console.cpp",
    '            if(!strcmp(line,"SYNC"))',
    """            if(!strcmp(line,"REPORT")){
                timing_report();
                counters();
                for(auto &g:timing::ground)
                    printf("POWER %.3f %.4f %u %.4f %u %u %u %u\\n",g.min_bus,sqrtf(g.max_mod2),g.sat,g.peak,
                           g.jump[0],g.jump[1],g.max_jump[0],g.max_jump[1]);
                return;
            }
            if(!strcmp(line,"ROWS") && !timing::measuring() && !b.active){
                for(unsigned i=0;i<timing::used;i++){
                    auto &r=timing::rows[i];
                    printf("ROW %u %u %u %d %.5f %.4f %.5f %.5f %.4f %.4f %.3f",r.us,r.dt,r.cost,r.state,
                           r.pitch,r.rate,r.speed,r.position,r.left,r.right,r.bus);
                    for(auto c:{r.l,r.r})
                        printf(" %u %.0f %.4f %.4f %.4f %.4f %.3f",unsigned(c.timestamp_us),c.encoder_direction,
                               c.comp,c.ref,c.iq_A,c.id_A,c.mechanical_speed_rad_s);
                    puts("");
                }
                puts("DONE");
                return;
            }
            if(!strcmp(line,"SYNC"))""",
)
edit(
    "console.cpp",
    "                    next.requested_us = now;",
    """                    timing::begins=now;
                    __atomic_store_n(&timing::enabled,1U,__ATOMIC_RELEASE);
                    next.requested_us = now;""",
)
# 仅导出树支持在待机时调整起立斜坡和反馈。每次 RUN 独立计数。
edit(
    "timing.h",
    "    inline unsigned used;",
    """    inline unsigned used;
    inline float ramp=80, kp=10, kd=1.05f, peak=4.8f;""",
)
edit(
    "controller/balance.cpp",
    "constexpr float MAX_LIFT_CURRENT_A = 4.8f;",
    "const float MAX_LIFT_CURRENT_A = timing::peak;",
)
edit(
    "controller/balance.cpp",
    "elapsed * (1.0f / 80000.0f)",
    "elapsed * (.001f / timing::ramp)",
)
edit(
    "controller/balance.cpp",
    "10.0f * measured.pitch_rad + 1.05f * measured.pitch_rate_rad_s",
    "timing::kp * measured.pitch_rad + timing::kd * measured.pitch_rate_rad_s",
)
edit(
    "console.cpp",
    '            if(!strcmp(line,"REPORT"))',
    """            float ramp,kp,kd,peak;
            if(!b.active && !b.recovering && sscanf(line,"SET %f %f %f %f",&ramp,&kp,&kd,&peak)==4
               && ramp>0 && peak>0 && peak<=4.8f){
                timing::ramp=ramp; timing::kp=kp; timing::kd=kd; timing::peak=peak;
                printf("SET %.3f %.3f %.3f %.3f\\n",ramp,kp,kd,peak);
                return;
            }
            if(!strcmp(line,"REPORT"))""",
)
edit(
    "console.cpp",
    "                    auto &r=timing::rows[i];",
    """                    if(i%8==0)vTaskDelay(pdMS_TO_TICKS(3));
                    auto &r=timing::rows[i];""",
)
edit(
    "console.cpp",
    "                    timing::begins=now;",
    """                    using namespace timing;
                    for(auto &h:stats)h={};
                    for(auto &w:wheel)w={};
                    for(auto &g:ground)g={};
                    overwritten[0]=overwritten[1]=deadline=used=0;
                    phase_min=4000; phase_max=-4000; min_margin=8000;
                    timing::begins=now;""",
)
edit("timing.h", "unsigned prev[2],", "unsigned older[2], isolated[2], prev[2],")
edit(
    "hw/motor.cpp",
    "                    g.prev[j]=code;",
    """                    if(g.older[j] && diff>=50 && abs(int(g.older[j])-int(g.prev[j]))>=50 &&
                       abs(int(g.older[j])-int(code))<25)++g.isolated[j];
                    g.older[j]=g.prev[j];
                    g.prev[j]=code;""",
)
edit(
    "console.cpp",
    "                counters();",
    """                counters();
                for(auto &g:timing::ground)printf("ISOLATED %u %u\\n",g.isolated[0],g.isolated[1]);""",
)
edit(
    "console.cpp",
    "            float ramp,kp,kd,peak;",
    """            balance::gains tuning;
            auto k=tuning.common;
            if(!b.active && !b.recovering && sscanf(line,"LQI %f %f %f %f %f",k,k+1,k+2,k+3,k+4)==5){
                balance::set_gains(tuning);
                printf("LQI %.8g %.8g %.8g %.8g %.8g\\n",k[0],k[1],k[2],k[3],k[4]);
                return;
            }
            float ramp,kp,kd,peak;""",
)
