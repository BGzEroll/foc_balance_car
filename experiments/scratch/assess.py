"""固定验证集与冻结盲测集均使用原始 200 Hz 入口。"""

import csv
import sys

import numpy as np

from refine import batch, grade
from world import alive, out, run


def model(name):
    key = name.split("/")[0]
    h = 0 if key.startswith(("m1", "m2", "mlp", "em", "rm")) else 32
    return (
        h,
        64 if not h else 32,
        int(not key.startswith("free")),
        1
        if key.startswith("integral")
        else 2
        if key.startswith("simple")
        else 6
        if key.startswith("park")
        else 5
        if key.startswith("stop")
        else 4
        if key.startswith("hold")
        else 3
        if key.startswith(("s3", "m1s"))
        else 0,
    )


def screen(key, p):
    settings = model(key)
    scores = []
    rows = []
    for level in [0, 1]:
        for j, (c, u) in enumerate(batch(9891, level, 1)):
            y = run(p, c, u, *settings)[0]
            ok = alive(y, len(u))
            v, w = y[:, 18], y[:, 20]
            gain = lambda a, z: a @ z / (a @ a) if a @ a else np.nan
            rows.append(
                [
                    ok,
                    abs(v[-80:]).mean(),
                    abs(w[-80:]).mean(),
                    gain(y[:, 1], v),
                    gain(y[:, 2], w),
                    np.ptp(y[-80:, 17]),
                    np.ptp(y[:, 17]),
                    np.sqrt(np.mean(y[-80:, 13:15] ** 2)),
                ]
            )
            scores.append(grade(y, len(u), j, 1))
    a = np.array(rows)
    return [
        np.mean(scores) + 0.15 * min(scores),
        a[:, 0].sum(),
        a[[0, 1, 8, 9], 0].sum(),
        *np.nanmean(a[:, 1:6], 0),
        np.max(a[[0, 1, 8, 9], 6]),
        a[:, -1].mean(),
    ]


def entry(p):
    name = p.parent.name
    return [name, p.stem, *np.round(screen(name, np.load(p)), 6)]


if __name__ == "__main__":
    w = csv.writer(sys.stdout, lineterminator="\n")
    w.writerow(
        "name model score ok rise v_tail yaw_tail gain turn_gain x_tail range iq_tail".split()
    )
    for name in sys.argv[1:]:
        f = out / name
        for p in sorted(f.glob("*.npy")):
            if p.stem in ("random", "stats", "initial"):
                continue
            if (
                p.stem.startswith("g")
                and int(p.stem[1:]) % 5
                and p.name != sorted(f.glob("g*.npy"))[-1].name
            ):
                continue
            w.writerow(entry(p))
            sys.stdout.flush()
