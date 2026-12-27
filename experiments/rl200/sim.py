import ctypes as ct
import json
import os
from pathlib import Path

import numpy as np

out = Path(os.environ["T"])
lib = ct.CDLL(str(out / "plant.so"))
ptr = ct.c_void_p
num = ct.c_int
lib.run.argtypes = [ptr, num, ptr, ptr, num, num, num, ptr, ptr, ptr]
lib.predict.argtypes = [ptr, num, num, num, ptr, ptr]
lib.predict.restype = None


def load(name="scene"):
    if not lib.load(os.fsencode(out / (name + ".xml"))):
        raise RuntimeError(name)


load()


def config(
    tilt=0.02,
    spin=0,
    mu=0.75,
    strength=1,
    left=1,
    lag=0.32,
    imu=3,
    bias=0,
    cog=0.35,
    friction=0.04,
    phase=1.2,
    voltage=8.15,
    hit=0,
    hit_s=0.7,
    continuous=0,
):
    return np.array(list(locals().values()), np.float32)


def run(c, commands, p=None, d=19, w=24, flags=1, observations=False, noise=None):
    tr = np.empty((len(commands), 33), np.float32)
    x = np.empty((len(commands), d), np.float32) if observations else None
    a = np.ascontiguousarray(commands, np.float32)
    c = np.pad(c, (0, 26 - len(c))).astype("f")
    if p is not None:
        p = np.ascontiguousarray(p, np.float32)
    n = lib.run(
        c.ctypes.data,
        len(a),
        a.ctypes.data,
        p.ctypes.data if p is not None else None,
        d,
        w,
        flags,
        tr.ctypes.data,
        x.ctypes.data if observations else None,
        noise.ctypes.data if noise is not None else None,
    )
    return (tr[:n], x[:n]) if observations else tr[:n]


def r15():
    data = json.loads(Path(__file__).with_name("r15.json").read_text())
    return np.concatenate(
        [
            np.array(v, np.float32).ravel()
            for k, v in data.items()
            if k.startswith("net.")
        ]
    )


def motion():
    u = np.zeros((1300, 2), np.float32)
    u[200:420, 0] = 0.065
    u[510:730, 0] = -0.065
    u[820:940, 0] = np.repeat([0.048, -0.048] * 2, 30)
    u[1000:1100, 1] = np.repeat([0.28, -0.28], 50)
    return u


if __name__ == "__main__":
    import time

    t = time.monotonic()
    for p in [None, r15()]:
        for a in [0.02, 0.15, 1.071, -0.961]:
            y = run(config(a), motion(), p)
            print(
                "cem" if p is not None else "lqi",
                a,
                len(y),
                y[0, 3],
                y[:, 3].min(),
                y[:, 3].max(),
                y[-1, [3, 7, 17]],
                y[:, 11:13].max(),
                np.argmax(y[:, 22]),
            )
    print(time.monotonic() - t)


def calibrated():
    cfg = np.loadtxt(Path(__file__).with_name("chosen.txt"), dtype=np.float32)
    if not (out / "fitted.xml").exists():
        import math
        import xml.etree.ElementTree as ET

        m = ET.parse(out / "scene.xml")
        for side, name, a in [(1, "p", 1.071), (-1, "n", 0.961)]:
            g = m.find(f'.//geom[@name="support_{name}"]')
            x = side * (0.035 * math.cos(a) + 0.0295 * math.sin(a))
            z = 0.035 * math.sin(a) - 0.0295 * math.cos(a)
            g.set("fromto", f"{x} -.036 {z} {x} .036 {z}")
            g.set("friction", ".55 .004 .0001")
        m.find("worldbody/geom").set("solref", ".02 1")
        m.write(out / "fitted.xml")
    load("fitted")
    return cfg
