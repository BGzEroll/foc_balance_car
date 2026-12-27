"""按固定初态比较候选。保留动作符号和独立停车代价。"""

import csv
import sys

import numpy as np
from train import cases as worlds

from evaluate import actor, cases, metrics, scenario
from sim import motion, run


def row(name):
    model = actor(name)
    result = [name]
    for dr in (False, True):
        scores = []
        for i in range(4):
            for k, (c, _) in enumerate(worlds(47762 + i, 2, dr)):
                if k not in (0, 6, 7):
                    continue
                if k:
                    if dr:
                        c[2] = 0.47 + 0.13 * i
                    y = run(c, np.zeros((600, 2), "f"), *model)
                    ok = len(y) == 600 and y[-1, 22] and abs(y[-1, 19]) < 0.13
                    scores.append(
                        [ok, np.ptp(y[:, 17]), np.max(abs(y[:, 13:15]))] + [np.nan] * 7
                    )
                else:
                    u = motion() * (-1) ** i
                    y = run(c, u, *model)
                    if len(y) != len(u):
                        scores.append([0, 1, 5, 0, 0, 0, 0, 1, 1, 1])
                        continue
                    gains = [
                        y[u[:, a] == v, b].mean() / v
                        for a, b, v in [
                            (0, 18, 0.065),
                            (0, 18, -0.065),
                            (1, 20, 0.28),
                            (1, 20, -0.28),
                        ]
                    ]
                    scores.append(
                        [np.nan] * 3
                        + gains
                        + [
                            np.ptp(y[-200:, 17]),
                            np.sqrt(np.mean((y[:, 20] - u[:, 1]) ** 2)),
                            np.sqrt(np.mean(y[:, 13:15] ** 2)),
                        ]
                    )
        result += list(np.nanmean(scores, axis=0).round(5))
    ok = alive = 0
    for i, case in enumerate(cases[:-1]):
        c, u = scenario(case, 420034 + 100 * i)
        y = run(c, u, *model)
        m = metrics(y, case, len(u))
        ok += m["passed"]
        alive += m["alive"]
    return result + [ok, alive]


if __name__ == "__main__":
    w = csv.writer(sys.stdout, lineterminator="\n")
    w.writerow(
        ["model"]
        + [
            pre + k
            for pre in ["nom_", "dr_"]
            for k in [
                "rise",
                "range",
                "peak",
                "pos",
                "neg",
                "yawp",
                "yawn",
                "stop",
                "yawerr",
                "rms",
            ]
        ]
        + ["pass", "alive"]
    )
    for name in sys.argv[1:]:
        w.writerow(row(name))
        sys.stdout.flush()
