"""只作部署前的独立接触试验，检查原机退出条件和实测误差范围。"""

import csv
import sys

import numpy as np

from evaluate import actor, cfg
from sim import out, run


def trial(name, rep=36):
    args = actor(name)
    rows = []
    for j in range(rep):
        seed = 71563 + j
        r = np.random.default_rng(seed)
        c = cfg.copy()
        c[0] = 1.071 if j % 2 else -0.961
        c[2:11] = [
            r.uniform(0.46, 0.94),
            r.uniform(0.86, 1.08),
            r.uniform(0.87, 1.05),
            r.uniform(0.1, 1.1),
            r.integers(2, 7),
            r.uniform(-0.048, 0.048),
            r.uniform(0.14, 0.88),
            r.uniform(0.02, 0.10),
            r.uniform(-3, 3),
        ]
        y = run(c, np.zeros((750, 2), "f"), *args)
        t = np.flatnonzero((abs(y[:, 3]) < 0.21) & (abs(y[:, 4]) < 3.5))
        k = t[0] if len(t) else len(y) - 1
        ok = bool(
            len(y) == 750
            and k < 220
            and abs(y[: k + 1, 3]).max() < 1.25
            and (k < 90 or abs(y[90, 3]) < abs(y[0, 3]) - 0.1)
            and abs(y[-200:, 3]).max() < 0.22
            and abs(y[-200:, 18]).max() < 0.25
        )
        rows.append(
            {
                "name": name,
                "seed": seed,
                "side": np.sign(c[0]),
                "ok": int(ok),
                "capture": k * 0.005,
                "range": np.ptp(y[:, 17]),
                "vmax": max(abs(y[:, 18])),
                "peak": abs(y[:, 13:15]).max(),
                "final": y[-1, 3],
                "time": y[-1, 0],
            }
        )
    print(
        name,
        sum(r["ok"] for r in rows),
        len(rows),
        max(r["range"] for r in rows),
        max(r["vmax"] for r in rows),
        max(r["peak"] for r in rows),
        flush=True,
    )
    with open(out / f"contact_{name}.csv", "w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


if __name__ == "__main__":
    for n in sys.argv[1:]:
        trial(n)
