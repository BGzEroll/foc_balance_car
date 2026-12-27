"""导出小型 Actor 与确定性的板端数值校验集。"""

import sys
from pathlib import Path

import numpy as np

from evaluate import actor, scenario
from sim import lib, out, run


def python_act(weights, x, width=24):
    x = x.astype("f")
    flip = np.ones(19, "f")
    flip[[0, 3, 5, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 18]] = -1
    h = np.concatenate((x, x * flip))
    start = 0
    for a, b in [(19, width), (width, width), (width, 2)]:
        m = weights[start : start + a * b].reshape(b, a)
        start += a * b
        h = h @ m.T + weights[start : start + b]
        start += b
        if b != 2:
            h = h / (1 + np.exp(-h))
    y, z = np.split(h, 2)
    return 4 * np.tanh((y - z) * 0.5)


def write_model(name, folder):
    folder = Path(folder)
    if Path(name).suffix == ".npy":
        p = np.load(name)
    else:
        p, d, w, flags = actor(name)
        assert (d, w, flags) == (19, 24, 1)
    xs = []
    for task in ["step", "reverse", "ride_n", "ride_p"]:
        c, u = scenario(task, 197162)
        _tr, x = run(c, u, p, observations=True)
        xs.extend(x[np.linspace(0, len(x) - 1, 20, dtype=int)])
    xs.extend(np.random.default_rng(188).choice([-5.0, 0.0, 5.0], (16, 19)))
    x = np.asarray(xs, dtype="f")
    y = python_act(p, x)
    z = np.zeros_like(y)
    for i in range(len(x)):
        lib.predict(p.ctypes.data, 19, 24, 1, x[i].ctypes.data, z[i].ctypes.data)
    print("host max", abs(z - y).max())
    np.savez(out / "vectors.npz", obs=x, python=y, cpp=z)

    def dump(a):
        return ",".join(f"{v:.9e}f" for v in np.ravel(a))

    (folder / "weights.h").write_text(
        "#pragma once\nnamespace policy { constexpr float weights[]={"
        + dump(p)
        + "}; }\n"
    )
    (folder / "vectors.h").write_text(
        "#pragma once\nconstexpr float vectors[][19]={"
        + ",".join("{" + dump(v) + "}" for v in x)
        + "};\n"
    )


if __name__ == "__main__":
    write_model(*sys.argv[1:3])
