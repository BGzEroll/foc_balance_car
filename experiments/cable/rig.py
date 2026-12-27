"""将显式配置的冻结网络和旧基线装入同一实验镜像，所有脉冲只由控制端按键发起。"""

import json
import shutil
import subprocess
import sys
from dataclasses import asdict
from pathlib import Path

from objects import nominal

from engine import model, np, out, run

root = Path(__file__).resolve().parent
s = root.parent / "scratch"
main = out / "lab/main"
name = sys.argv[1]
gamepad = "--gamepad" in sys.argv
p, cfg = model(name)
assert cfg.dim in (20, 22, 26, 28) and cfg.mirror and cfg.direct and not cfg.clear
subprocess.run(
    [
        sys.executable,
        s / "deploy.py",
        "holdbrake.npy",
        "m1v/best.npy",
        "--gamepad" if gamepad else "--brake",
    ],
    check=True,
)


def edit(file, old, new):
    f = main / file
    text = f.read_text()
    assert text.count(old) == 1, (file, old)
    f.write_text(text.replace(old, new))


for f in ["drive.cpp", "drive.h"]:
    shutil.copy(root / f, main / f)
edit("CMakeLists.txt", '"actor.cpp"', '"actor.cpp" "drive.cpp"')


def dump(a):
    return "{" + ",".join(f"{x:.9e}f" for x in a.ravel()) + "}"


f = main / "weights.h"
text = f.read_text()
i = text.index("inline constexpr float n2[]")
j = text.index("inline constexpr float n3[]")
text = text[:i] + "inline constexpr float n2[]=" + dump(p) + ";\n" + text[j:]
f.write_text(
    text
    + '\n#include "drive.h"\nnamespace expnet{constexpr int dim=%d,ref=%d,encoding=%d;}\n'
    % (cfg.dim, cfg.reference, cfg.encoding)
)
np.save(out / "slot2.npy", p)
(out / "actor.json").write_text(json.dumps(dict(name=name, **asdict(cfg)), indent=2))
u = np.zeros((1024, 17), "f")
u[80:240, 0] = 0.15
u[380:515, 0] = -0.14
u[410:540, 1] = 0.63
u[620:750, 6] = 0.07
u[:, 12] = 0.045
y, x, h = run(p, nominal(), u, cfg)
assert len(x) == 1024
np.save(out / "vectors.npy", x)
(main / "test.h").write_text(
    "constexpr float sequence[][expnet::dim]={" + ",".join(dump(a) for a in x) + "};"
)
if gamepad:
    # 手柄试驾固定使用新策略槽位，沿用无串口运动入口的手柄模板。
    edit(
        "weights.h",
        "inline uint32_t selected=1;",
        "inline constexpr uint32_t selected=2;",
    )
else:
    edit("main.cpp", '#include "vectors.h"', '#include "vectors.h"\n#include "test.h"')
    f = main / "main.cpp"
    text = f.read_text()
    i = text.index("scratch::predict")
    j = text.index(";", i) + 1
    f.write_text(
        text[:i]
        + "if(id==2)cable::predict(expnet::nets[id],expnet::dim,sequence[i],mem.h,z);else "
        + text[i:]
    )
    edit("main.cpp", "jm+-bf<>", "ABFJOSLRUVXYZMjm+-bf<>")
    edit("balance.cpp", "owner = lab::unified ? 2 : 0;", "owner = 2;")
edit(
    "balance.cpp",
    "static scratch::memory state{};",
    "static scratch::memory state{};static cable::memory observer{};",
)
f = main / "balance.cpp"
text = f.read_text().replace("state = {};", "state = {};observer={};")
i = text.index("if(frame.net == 0")
text = (
    text[:i]
    + """if(frame.net==2){
    cable::sample input{s.pitch,s.rate,s.roll,s.roll_rate,s.yaw,s.yaw_rate,s.x,s.v,s.wl,s.wr,s.iq_l,s.iq_r,-frame.w[0].comp,frame.w[1].comp,s.volt};
    if(observer.tick){observer.last[0]=-frame.w[0].req;observer.last[1]=frame.w[1].req;}
    float x[expnet::dim],z[2];
    cable::observe(observer,input,frame.forward,frame.turn,x,expnet::dim,expnet::ref,expnet::encoding);
    cable::predict(expnet::nets[2],expnet::dim,x,observer.h,z);
    frame.action[0]=4*tanhf(z[0]-z[1]);frame.action[1]=4*tanhf(z[0]+z[1]);frame.h0=observer.h[0];frame.h1=observer.h[1];
    }else """
    + text[i:]
)
f.write_text(text)
if not gamepad:
    edit(
        "balance.cpp",
        "float il = 0, ir = 0;",
        """float il=0,ir=0;
        if(control.active && tick>=80){
          const unsigned k=tick-80;
          if((op=='A'||op=='B')&&k<560)lab::forward=op=='A'?-.04f:.04f;
          if((op=='F'||op=='J')&&k<360)lab::forward=op=='F'?-.10f:.10f;
          if((op=='O'||op=='S')&&k<160)lab::forward=op=='O'?-.24f:.24f;
          if((op=='L'||op=='R')&&k<220) lab::forward=op=='L'?-.15f:.15f;
          if((op=='U'||op=='V')&&k<120) lab::forward=op=='U'?-.10f:.10f;
          if((op=='X'||op=='Y')&&k<118){
            lab::forward=op=='X'?-.095f:.095f;
            if(k>=24&&k<100)lab::turn=op=='X'?-.38f:.38f;
          }
          if((op=='Z'||op=='M')&&k<200)lab::forward=(op=='Z'?1.f:-1.f)*(k<100?-.12f:.12f);
        }""",
    )
subprocess.run(
    [
        "clang-format",
        "-i",
        main / "main.cpp",
        main / "balance.cpp",
        main / "drive.cpp",
        main / "drive.h",
    ],
    check=True,
)
