"""局部闭环偏差回放，选取首次接管与低速反向制动后的独立片段。"""

import sys

import numpy as np

from evaluate import actor, cfg, rms
from sim import run


def bias_case(bias, tau=0):
    c = np.r_[cfg, [0.112, tau]].astype("f")
    c[0] = 0
    c[7] = bias
    return c


def assess(name):
    args = actor(name)
    rows = []
    for bias, tau in [(-0.046, 4), (-0.035, 0), (-0.01, 0), (0.028, 0), (-0.046, 0)]:
        t = run(bias_case(bias, tau), np.zeros((2300, 2), "f"), *args)
        rows.append(
            [t[-1, 17], max(abs(t[:, 17])), rms(t[:, 18]), rms(t[:, 13:15]), len(t)]
        )
    return np.array(rows)


if __name__ == "__main__":
    for name in sys.argv[1:]:
        a = assess(name)
        print(
            name,
            a[:, 0].round(4),
            a[:, 1].mean().round(4),
            a[:, 3].mean().round(3),
            a[:, -1].min(),
        )
