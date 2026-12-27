"""实车反馈前后的仿真覆盖。用 w、p 决策，W、K 和第二批留出。"""

import csv
import sys

import numpy as np

from objects import floor_family, measured_family
from read import read
from road import events, stimulus
from world import domain, out, run


def adjust(c, r):
    # 更宽的静滑摩擦、空间扰动和偏置分布。不改变实车。
    c[8] = r.uniform(0.42, 1.28)
    c[9] = r.uniform(0.068, 0.155)
    c[31] = r.uniform(0.018, 0.092)
    c[30] = r.uniform(0.008, 0.035)
    c[21] = r.uniform(-0.023, 0.015)
    return c


def measure(y, i, n):
    b = y[i : i + n]
    s = y[i + n : i + n + 400]
    return [
        b[:, 8].mean(),
        b[:, 6].mean(),
        np.ptp(y[i : i + n + 80, 7]),
        np.ptp(y[i : i + n + 80, 5]),
        np.std(s[-100:, 8]),
        np.std(s[-100:, 4]),
        np.ptp(s[:, 7]),
        np.ptp(b[:, 3]),
        np.sqrt((b[:, 13:15] ** 2).mean()),
    ]


def compare(name, key):
    a = read(name)
    a = a[(a.owner == 2) & (a.net == 1) & (a.key == ord(key))]
    if not len(a):
        return
    y = np.zeros((len(a), 18))
    y[:, [3, 4, 5, 6, 7, 8, 13, 14]] = np.array(
        [a.pitch, a.rate, a.yaw, a.yr, a.x, a.v, a.liq, a.riq]
    ).T
    z = stimulus(key)
    p = np.load(out / name / "slot1.npy")
    shape = np.load(out / name / "specs.npy")[1]
    data = [("real", 0, y)]
    for j in range(16):
        for rev in [0, 1, 2, 3]:
            r = np.random.default_rng(j + 7171)
            c = domain(r, 1)
            if rev == 1:
                adjust(c, r)
            if rev == 2:
                measured_family(c, r)
            if rev == 3:
                floor_family(c, r)
            c[0] = a.pitch[0] - c[7] - c[21]
            c[1] = a.rate[0]
            c[11] = a.volt[0]
            t = run(p, c, z, *shape)[0]
            data.append((["base", "wide", "stick", "floor"][rev], j, t))
    with open(out / f"compare_{name}_{key}.csv", "w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            "name key model seed event v yaw dx dyaw vsd rsd xrange prange iq".split()
        )
        for model, j, t in data:
            for k, (i, n, *_) in enumerate(events(key)):
                if model == "real":
                    idx = np.searchsorted(a.seq, a.seq[0] + i)
                    if (
                        idx + n + 400 > len(t)
                        or a.seq[idx] != a.seq[0] + i
                        or a.seq[idx + n + 399] != a.seq[idx] + n + 399
                    ):
                        continue
                    i = idx
                if i + n + 400 <= len(t):
                    w.writerow([name, key, model, j, k, *measure(t, i, n)])


if __name__ == "__main__":
    compare(*sys.argv[1:])
