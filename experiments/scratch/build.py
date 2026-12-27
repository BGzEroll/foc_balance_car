import os
import subprocess
import sys
from pathlib import Path

import mujoco

s = Path(__file__).resolve().parent
e = s.parent / "rl200"
out = Path(os.environ["T"])
subprocess.run([sys.executable, e / "build.py", out], check=True)
lib = Path(mujoco.__file__).parent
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
        lib / "include",
        "-I",
        e.parents[1] / "firmware/main",
        "-I",
        out,
        s / "actor.cpp",
        s / "arena.cpp",
        next(lib.glob("libmujoco.so.*")),
        f"-Wl,-rpath,{lib}",
        "-o",
        out / "arena.tmp",
    ],
    check=True,
)
(out / "arena.tmp").replace(out / "arena.so")
from sim import calibrated

calibrated()
