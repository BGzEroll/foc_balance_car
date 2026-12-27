"""同一瓷砖、正支撑起立的额外独立初始相位。使用原起立超时及接管条件。"""

import sys

import numpy as np

from bias import bias_case
from evaluate import actor
from sim import motion, out, run


def gate(name):
    rows = []
    for seed in range(64000, 64048):
        r = np.random.default_rng(seed)
        c = bias_case(r.uniform(-0.012, 0.012))
        c[0] = 1.071
        c[2:7] = (
            r.uniform(0.58, 0.79),
            r.uniform(0.89, 1.02),
            r.uniform(0.93, 1.04),
            r.uniform(0.22, 0.85),
            r.integers(2, 6),
        )
        c[8:11] = r.uniform(0.18, 0.68), r.uniform(0.04, 0.09), r.uniform(-3, 3)
        u = motion()
        y = run(c, u, *actor(name))
        cap = np.flatnonzero((abs(y[:, 3]) < 0.21) & (abs(y[:, 4]) < 3.5))
        i = int(cap[0]) if len(cap) else len(y) - 1
        ok = (
            len(y) == len(u)
            and i <= 220
            and abs(y[: i + 1, 3]).max() <= 1.25
            and (i <= 90 or abs(y[90, 3]) <= abs(y[0, 3]) - 0.10)
            and abs(y[-100:, 3]).max() < 0.15
        )
        rows.append(
            (
                seed,
                int(ok),
                i * 0.005,
                np.ptp(y[:, 17]),
                abs(y[:, 18]).max(),
                abs(y[:, 13:15]).max(),
            )
        )
    print(
        name,
        "positive",
        np.array(rows)[:, 1].sum(),
        "of",
        len(rows),
        np.array(rows)[:, 2:].max(0),
    )
    np.savetxt(
        out / ("gate_" + name + ".csv"),
        rows,
        delimiter=",",
        fmt="%.7g",
        header="seed,ok,capture_s,travel,vpeak,ipeak",
    )


if __name__ == "__main__":
    for name in sys.argv[1:]:
        gate(name)
