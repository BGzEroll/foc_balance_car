"""生成只含碰撞几何的模型，编译并链接本机 MuJoCo，离线重用固件控制周期。"""

import subprocess as sp
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

from replay import extract, main, root

here = Path(__file__).resolve().parent
out = Path(sys.argv[1]).resolve()
out.mkdir(exist_ok=True, parents=True)
m = ET.parse(root / "simulation/mujoco/balance_car.xml")
r = m.getroot()
r.remove(r.find("asset"))
for b in r.iter("body"):
    for g in b.findall("geom"):
        if g.get("type") == "mesh":
            b.remove(g)
ground = r.find("worldbody/geom")
ground.set("priority", "2")
r.find("option").set("iterations", "6")
m.write(out / "base.xml")
body = r.find("worldbody/body")
# 由静止支撑角确定接触点。前后两块圆角接触面用沿轮轴的胶囊表示。
import math

for side, angle in [(1, 1.071), (-1, 0.961)]:
    x = side * (0.050 * math.cos(angle) + 0.0295 * math.sin(angle))
    z = 0.050 * math.sin(angle) - 0.0295 * math.cos(angle)
    ET.SubElement(
        body,
        "geom",
        name="support_" + ("p" if side == 1 else "n"),
        type="capsule",
        priority="3",
        friction=".22 .004 .0001",
        size=".003",
        fromto=f"{x} -.036 {z} {x} .036 {z}",
    )
m.write(out / "scene.xml")
base = (
    extract((main / "balance.cpp").read_text())
    .replace("static session control{};", "auto& control=instance;")
    .replace("void tick()", "session instance{}; void tick()")
)
stub = (
    (here / "replay.cpp")
    .read_text()
    .split("// INSERT")[0]
    .replace("stick, 0,", "stick, rotation,")
    .replace("float pitch,", "float rotation,heading,yr,odom; float pitch,")
)
stub = stub.replace(
    "s.imu.angle[0]",
    "s.imu.angle[2]=heading;s.imu.gyro[2]=yr*cosf(pitch);s.left_encoder.angle_rad=s.right_encoder.angle_rad=odom/.0325f-pitch;s.imu.angle[0]",
)
(out / "controller.inc").write_text(stub + base)
lib = Path(mujoco.__file__).parent
sp.run(
    [
        "g++",
        "-O3",
        "-fno-math-errno",
        "-ffp-contract=fast",
        "-march=native",
        "-std=c++17",
        "-fPIC",
        "-shared",
        "-I",
        lib / "include",
        "-I",
        main,
        "-I",
        out,
        here / "plant.cpp",
        next(lib.glob("libmujoco.so.*")),
        f"-Wl,-rpath,{lib}",
        "-o",
        out / "new.so",
    ],
    check=True,
)
(out / "new.so").replace(out / "plant.so")
