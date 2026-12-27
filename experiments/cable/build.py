import os
import subprocess
import sys
from pathlib import Path

import mujoco

dest = Path(os.environ["T"])
root = Path(__file__).resolve().parent
m = Path(mujoco.__file__).parent
subprocess.run([sys.executable, root.parent / "rl200/build.py", dest], check=True)
from sim import calibrated

calibrated()
subprocess.run(
    [
        "g++",
        "-O3",
        "-ffast-math",
        "-fno-finite-math-only",
        "-march=native",
        "-std=c++17",
        "-fPIC",
        "-shared",
        "-I",
        m / "include",
        "-I",
        root.parents[1] / "firmware/main",
        "-I",
        dest,
        root / "cable.cpp",
        root / "drive.cpp",
        root.parent / "scratch/actor.cpp",
        next(m.glob("libmujoco.so.*")),
        f"-Wl,-rpath,{m}",
        "-o",
        dest / "cable.tmp",
    ],
    check=True,
)
(dest / "cable.tmp").replace(dest / "cable.so")
