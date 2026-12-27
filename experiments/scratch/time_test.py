"""冻结校时前后的 72 秒输入并核对每个因素。"""

import csv

import numpy as np
from suite import switch

from world import nominal, out, run

p = np.load(out / "g1/warm.npy")
c = nominal()
c[18] = 1
u = np.zeros((1802, 2), "f")
y = run(p, c, u)[0]
assert len(y) == len(u)
for i in [0, 320, 1598, 1599, 1600, 1601, 1640, 1800]:
    t = i * 0.005 - 8
    a = [8.15, 0.5, 4, 0.95, 0.31831, 1]
    if i >= 1600:
        f = 0.72 + 0.28 * np.exp(-0.22 * t)
        a = [
            8.19 - 0.31 * t,
            5 + 3 * np.sin(17.1 * t) * np.cos(4.2 * t),
            6 + 2.5 * np.sin(8.21 * t),
            0.95 * f,
            1.8,
            0.67 / f,
        ]
    b = y[i, [32, 40, 41, 42, 43, 44]]
    print(i, round(y[i, 0], 4), *b)
    assert np.allclose(a, b, atol=1e-5)
u = switch(np.arange(14400) * 0.005)
assert (
    np.allclose(abs(u).max(0), [0.42, 1.7]) and not u[:111].any() and not u[-400:].any()
)
rows = []
for label in ("before", "after"):
    files = sorted((out / label).glob("*.csv"))
    assert len(files) == 19
    for f in files:
        with f.open() as fp:
            rows += list(csv.DictReader(fp))
with open("switch.csv", "w") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
for name in ["lqi", "policy555", "fit2", "fp2"]:
    for label in ["before", "after"]:
        x = [
            r
            for r in rows
            if r["name"] == name and r["mode"] == "1" and r["variant"] == label
        ]
        print(
            name,
            label,
            len(x),
            sum(int(r["alive"]) for r in x),
            sum(int(r["passed"]) for r in x),
        )
