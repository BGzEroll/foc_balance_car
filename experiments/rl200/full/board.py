"""生成单独测试副本。串口选模只在未使能时用，实车不更新权重。"""

import subprocess
import sys
from pathlib import Path

import numpy as np

from evaluate import actor
from export import python_act
from sim import lib, out

here = Path(__file__).resolve().parent.parent
lab = Path(sys.argv[1]).resolve()
names = sys.argv[2:]
subprocess.run(
    [sys.executable, here / "instrument.py", lab], cwd=here.parents[1], check=True
)
subprocess.run([sys.executable, here / "deploy.py", lab], check=True)
p = lab / "main"


def edit(file, a, b):
    f = p / file
    s = f.read_text()
    assert s.count(a) == 1, a
    f.write_text(s.replace(a, b))


def dump(a):
    return ",".join(f"{x:.9e}f" for x in a)


obs = np.load(here / "vectors.npz")["obs"].copy()
obs[64:80] = np.load(Path(__file__).with_name("live_inputs.npy"))
(p / "vectors.h").write_text(
    "#pragma once\nconstexpr float vectors[][19]={"
    + ",".join("{" + dump(x) + "}" for x in obs)
    + "};\n"
)
with open(p / "weights.h", "w") as f:
    f.write("#pragma once\nnamespace policy {\n")
    for i, name in enumerate(names):
        if name.endswith(".npy"):
            weights = np.load(name)
        else:
            weights = actor(name)[0]
        w = {1130: 24, 5570: 64, 19330: 128}.get(len(weights))
        assert w, len(weights)
        a = np.empty((len(obs), 2), "f")
        for j, x in enumerate(obs):
            lib.predict(weights.ctypes.data, 19, w, 1, x.ctypes.data, a[j].ctypes.data)
        y = python_act(weights, obs, w)
        print(name, w, abs(y - a).max())
        np.savez(out / f"vectors{i}.npz", python=y, cpp=a, obs=obs, weights=weights)
        f.write(f"inline constexpr float net{i}[]={{" + dump(weights) + "};\n")
    f.write(
        "inline const float* const nets[]={"
        + ",".join(f"net{i}" for i in range(len(names)))
        + "};\ninline uint32_t selected=1;\n}\n"
    )
for file in ["main.cpp", "balance.cpp"]:
    edit(file, "policy::weights,19,24", "policy::nets[policy::selected],19,24")
edit(
    "main.cpp",
    " if(c=='v'){",
    r"""
 if(c>='0' && c<='2' && !balance::active){
   policy::selected=c-'0';printf("NET %u\n",unsigned(policy::selected));
 }
 if(c=='h' && !balance::active){
   for(int k=3;k<5;k++)for(int i=0;i<96;i++){
      float y[2]; uint32_t t=esp_timer_get_time();
      policy::act(policy::nets[k],19,k==3?64:128,true,false,vectors[i],y);
      uint32_t dt=uint32_t(esp_timer_get_time())-t;
      printf("WIDE %d %d %.9g %.9g %u\n",k,i,y[0],y[1],unsigned(dt));
      vTaskDelay(1);
   }
 }
 if(c=='v'){""",
)
edit("main.cpp", "zjm+-bf<>", "zjmnk+-bf<>")
edit(
    "balance.cpp",
    "if(op=='m' && control.active)",
    "if((op=='m'||op=='n'||op=='k') && control.active)",
)
edit(
    "balance.cpp",
    "if(tick>=1300)op=0;",
    """if(op=='n'){lab::forward*=-1;lab::turn*=-1;}
 if(op=='k'){
   float d=tick>=160&&tick<345?1:tick>=480&&tick<665?-1:0;
   lab::forward=d*.085f;lab::turn=d*.32f;
 }
 if(tick>=1300)op=0;""",
)
subprocess.run(["clang-format", "-i", *p.glob("*.cpp")], check=True)
