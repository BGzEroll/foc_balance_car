"""相同对象和方向，按真实松杆车速匹配。未命中和跌倒均留记录。"""

import csv
import sys
from multiprocessing import Pool

import numpy as np

from brake_eval import metrics
from joystick import playback
from objects import domain, floor_family
from world import alive, out, run


def trial(arg):
    name, j = arg
    p = np.load(out / name)
    r = np.random.default_rng(286452 + j)
    c = floor_family(domain(r, 1, unseen=j % 3 == 2), r)
    mode = 6 if name.startswith("park") else 5 if name.startswith("stop") else 4
    rows = []
    for mag in np.arange(0.1, 0.61, 0.025):
        a = np.zeros((1080, 7), "f")
        a[:, 0] = (
            np.interp(np.arange(len(a)), [0, 80, 108, 430, 442], [0, 0, 1, 1, 0])
            * (0.03 + 0.97 * mag / 0.6)
            * (-1) ** j
        )
        a[:, :2] = playback(a[:, :2], np.random.default_rng(44210 + j))
        y = run(p, c, a, mode=mode)[0]
        ok = alive(y, len(a)) and np.max(abs(y[:, 3])) < 0.82
        row = dict(model=name, j=j, mag=round(mag, 3), ok=int(ok))
        if ok:
            row.update(metrics(y))
        rows.append(row)
    return rows


if __name__ == "__main__":
    models = sys.argv[1:]
    with Pool(10) as pool:
        rows = [
            r
            for b in pool.map(trial, [(name, j) for name in models for j in range(16)])
            for r in b
        ]
    with open(out / "matched.csv", "w") as f:
        w = csv.DictWriter(f, fieldnames=max(rows, key=len).keys(), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    for name in models:
        for speed in [0.18, 0.35, 0.5]:
            a = []
            for j in range(16):
                t = [
                    x
                    for x in rows
                    if x["model"] == name
                    and x["j"] == j
                    and x["ok"]
                    and abs(x["v0"] - speed) < 0.026
                ]
                if t:
                    a.append(min(t, key=lambda r: abs(r["v0"] - speed)))
            print(
                name,
                speed,
                len(a),
                *np.round(
                    [
                        np.median([x[k] for x in a])
                        for k in ("v0", "brake", "rebound", "v_gain", "peak")
                    ],
                    4,
                ),
                flush=True,
            )
