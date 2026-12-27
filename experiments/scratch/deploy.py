"""从独立固件副本生成可还原的实验入口，选模只允许在未使能时执行。"""

import shutil
import subprocess
import sys
from pathlib import Path

from assess import model
from road import header, stimulus, trials
from world import nominal, np, out, run

S = Path(__file__).resolve().parent
root = S.parents[1]
E = S.parent / "rl200"
gamepad = "--gamepad" in sys.argv
brake = "--brake" in sys.argv
lab = out / "lab"
p = lab / "main"
for script in ["instrument.py", "deploy.py"]:
    subprocess.run([sys.executable, E / script, lab], cwd=root, check=True)


def change(f, a, b):
    file = p / f
    s = file.read_text()
    assert s.count(a) == 1, (a, f)
    file.write_text(s.replace(a, b))


def dump(x):
    return "{" + ",".join(f"{a:.9e}f" for a in x.ravel()) + "}"


for f in ["actor.cpp", "actor.h"]:
    shutil.copy(S / f, p / f)
change("CMakeLists.txt", '"main.cpp"', '"main.cpp" "actor.cpp"')
(p / "road.h").write_text(header())
with open(p / "weights.h", "w") as f:
    f.write(
        '#pragma once\n#include "actor.h"\nnamespace expnet {inline uint32_t selected=1;\n'
    )
    specs = []
    for i, name in enumerate(["fit2", sys.argv[1], sys.argv[2], "555"]):
        if i in [0, 3]:
            weight = np.load(E / ("full/fit2.npy" if i == 0 else "policy555.npy"))
            specs.append([0, 24, 1, 0])
        else:
            weight = np.load(out / name)
            specs.append(model(name))
        np.save(out / f"slot{i}.npy", weight)
        f.write(f"inline constexpr float n{i}[]=" + dump(weight) + ";\n")
    f.write(
        "inline const float*const nets[]={n0,n1,n2,n3};\ninline constexpr int32_t config[][4]={"
        + ",".join("{" + ",".join(map(str, k)) + "}" for k in specs)
        + "};}\n"
    )
np.save(out / "specs.npy", specs)
# 在实验板离线重复 128 个冻结向量，检查隐藏状态和复位。
c = nominal()
c[0] = -0.961
a = stimulus("w")
y, x, hs = run(np.load(out / "slot1.npy"), c, a, *specs[1])
r = np.random.default_rng(651)
obs = x[np.linspace(0, len(x) - 1, 128, dtype=int)].copy()
obs[-8:] = r.choice([-5.0, 0, 5.0], (8, 16))
np.save(out / "frozen.npy", obs)
(p / "vectors.h").write_text(
    "#pragma once\nconstexpr float vectors[][16]={"
    + ",".join(dump(v) for v in obs)
    + "};"
)
change(
    "lab.h",
    "float action[2]{},roll=0,roll_rate=0;",
    """float action[2]{},roll=0,roll_rate=0;
 float angles[2]{},pulse[2]{},applied[2]{},h0=0,h1=0;
 uint32_t net=0;""",
)
change("main.cpp", "4096, nullptr", "6144, nullptr") if "4096, nullptr" in (
    p / "main.cpp"
).read_text() else change("main.cpp", "4096,nullptr", "6144,nullptr")
m = p / "main.cpp"
s = m.read_text()
s = (
    s[: s.index(" if(c=='v')")]
    + r"""
 if(c>='0'&&c<='3'&&!balance::active){expnet::selected=c-'0';printf("NET %u\n",unsigned(expnet::selected));}
 if(c=='v'&&!balance::active){
    for(int id=1;id<=2;id++){
        scratch::memory mem{};
        auto cfg=expnet::config[id];uint32_t peak=0;
        for(int i=0;i<1024;i++){
            if(i==768)mem={};
            float z[2];uint32_t t=esp_timer_get_time();
            scratch::predict(expnet::nets[id],cfg[0],cfg[1],cfg[2],vectors[i%128],mem.h,z);
            float l=4*tanhf(z[0]-z[1]),r=4*tanhf(z[0]+z[1]);
            uint32_t dt=uint32_t(esp_timer_get_time())-t;
            if(dt>peak)peak=dt;
            printf("TEST %d %d %.9g %.9g %.9g %.9g %u\n",id,i,l,r,mem.h[0],mem.h[1],unsigned(dt));
            if(i%4==3)vTaskDelay(1);
        }
        printf("PEAK %d %u\n",id,unsigned(peak));
    }
 }
"""
    + s[s.index(" if(c=='u'") :]
)
s = (
    s.replace("packet,&f,140", "packet,&f,sizeof(f)")
    .replace("packet[144]", "packet[180]")
    .replace("==140", "==176")
    .replace("packet,140", "packet,176")
    .replace("packet+140", "packet+176")
    .replace("buf[194]", "buf[242]")
    .replace("i<144", "i<180")
    .replace("buf[193]", "buf[241]")
    .replace(".data(),194", ".data(),242")
)
s = s.replace("zjm+-bf<>", "jm+-bf<>" + "".join(trials))
if brake:
    from tracks import render

    keys, code = render()
    (p / "road.h").write_text(header() + code)
    s = s.replace("jm+-bf<>", "jm+-bf<>" + keys)
if gamepad:
    # 实车手柄版只保留状态查询和急停，禁止串口选模、起立及注入运动。
    s = s[: s.index(" if(c>='0'")] + s[s.index(" if(c=='x')") :]
    s = s.replace("void probe(void*){", "void probe(void*){motor::collecting=true;")
    s = s.replace(
        " motor::report();",
        r"""
 gamepad::state pad{};
 gamepad::get_state(pad);
 printf("PAD connected=%d neutral=%d slot=%u\n",pad.connected,pad.neutral_seen,unsigned(expnet::selected));
 motor::report();""",
    )
m.write_text(s)
f = p / "balance.cpp"
s = f.read_text()
s = '#include "road.h"\n' + s
s = s.replace(
    "static policy::memory memory{};",
    "static policy::memory memory{}; static scratch::memory state{};",
)
s = s.replace("memory={};", "memory={};state={};")
s = s.replace(
    " if(op=='m' && control.active){",
    """ float il=0,ir=0;
 if(control.active){
   for(const auto& ev:road::events)if(op==ev.key){
      if(tick>=ev.start && tick<ev.start+ev.length){lab::forward=ev.v;lab::turn=ev.w;il=ev.left;ir=ev.right;}
   }
 }
 if(op=='m' && control.active){""",
)
s = s.replace(
    " lab::snapshot(frame);",
    """ lab::snapshot(frame);
 frame.angles[0]=wheel_angle_rad[0];frame.angles[1]=wheel_angle_rad[1];
 frame.pulse[0]=il;frame.pulse[1]=ir;
 frame.net=expnet::selected;""",
)
s = s.replace(
    "    if(memory.initialized)",
    """    if(frame.net==0||frame.net==3){
    if(memory.initialized)""",
)
s = s.replace(
    "policy::act(policy::weights,19,24,true,false,x,frame.action);",
    """policy::act(expnet::nets[frame.net],19,24,true,false,x,frame.action);
    }else{
      scratch::observation input{s.pitch,s.rate,s.roll,s.roll_rate,s.yaw,s.yaw_rate,s.x,s.v,s.wl,s.wr,s.iq_l,s.iq_r,s.dist_l,s.dist_r,s.volt};
      if(state.init){state.last[0]=-frame.w[0].req;state.last[1]=frame.w[1].req;}
      float x[16],logits[2];auto cfg=expnet::config[frame.net];
      scratch::observe(state,input,frame.forward,frame.turn,x,cfg[3]);
      scratch::predict(expnet::nets[frame.net],cfg[0],cfg[1],cfg[2],x,state.h,logits);
      frame.action[0]=4*tanhf(logits[0]-logits[1]);frame.action[1]=4*tanhf(logits[0]+logits[1]);
      frame.h0=state.h[0];frame.h1=state.h[1];
    }""",
)
s = s.replace(
    "output u{{frame.action[0],frame.action[1]}};",
    """output u{{clamp(frame.action[0]+il,4.f),clamp(frame.action[1]+ir,4.f)}};
      frame.applied[0]=u.current_a[0];frame.applied[1]=u.current_a[1];""",
)
s = s.replace(
    "const output command =\n                            update",
    "output command =\n                            update",
)
s = s.replace(
    "                        if(!isfinite(command.current_a[0])",
    """                        command.current_a[0]=clamp(command.current_a[0]+il,4.f);
                        command.current_a[1]=clamp(command.current_a[1]+ir,4.f);
                        frame.applied[0]=command.current_a[0];frame.applied[1]=command.current_a[1];
                        if(!isfinite(command.current_a[0])""",
)
if brake:
    s = s.replace("if(live.connected){", "if(live.connected && !op){")
    s = s.replace(
        " float il=0,ir=0;",
        " float il=0,ir=0;if(control.active)sticks::play(op,tick,lab::forward,lab::turn);",
    )
if gamepad or brake:
    # 最小触地倾角约 0.95 rad。预留实测快速翻转时的采样与估计滞后。
    # 允许从原支撑侧起立，越过直立后不得带电撞向另一侧支撑板。
    s = s.replace(
        "control.recovery_start_pitch=fabsf(measured.pitch_rad);",
        "control.recovery_start_pitch=measured.pitch_rad;",
    )
    s = s.replace(
        "tilt>control.recovery_start_pitch-.10f",
        "tilt>fabsf(control.recovery_start_pitch)-.10f",
    )
    s = s.replace(
        "if(control.active&&upright_cos<cosf(max_tilt_rad)){standby(control);}",
        """if(upright_cos<cosf(.82f) && (control.active ||
           (control.recovering && measured.pitch_rad*control.recovery_start_pitch<0))){
            standby(control);control.output_enabled=false;
        }""",
    )
    # 只调整试驾版的摇杆满量程，保持训练及历史评价的物理单位。
    s = s.replace("manual_speed_m_s = 0.9f;", "manual_speed_m_s = 0.6f;")
    s = s.replace(
        "manual_yaw_rate_rad_s = 3.1415926536f;",
        "manual_yaw_rate_rad_s = 3.1415926536f * (2.f / 3.f);",
    )
if gamepad:
    # RB 每次起立都由槽位 1 独立输出，LB 后再次起立仍走相同路径。
    s = s.replace("owner=lab::unified?2:0;", "owner=2;")
f.write_text(s)
subprocess.run(["clang-format", "-i", *p.glob("*.cpp"), p / "actor.h"], check=True)
