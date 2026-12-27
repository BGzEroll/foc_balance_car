"""用封存对象在同一批轨迹复核旧增益和正确增益的排序。"""

import csv

import numpy as np

from scale import batch
from sim import out, r15, run
from support import objective


def pair(p, cases):
    a = []
    for i, (c, u) in enumerate(cases):
        y = run(c, u, p)
        val = objective(y, len(u))
        if i < 6:
            val -= (
                3 * (np.ptp(y[:, 17]) > 0.35)
                + 0.7 * max(abs(y[:, 18]))
                + 0.5 * np.mean(y[:, 13:15] ** 2)
            )
            if len(y) < len(u) or abs(y[-1, 3]) > 0.22:
                val -= 7
            a.append([val, val])
        else:
            j = i % 2
            x = y[:, 1 + j]
            a.append(
                [
                    val - 2 * min(abs(x @ y[:, k] / max(0.01, x @ x) - 0.88), 1)
                    for k in (18 + j, 18 + 2 * j)
                ]
            )
    return np.mean(a, axis=0) + 0.15 * np.min(a, axis=0)


base = out.parent
models = {
    "r15": r15(),
    "731": np.load(out / "scale731/best.npy"),
    "patched": np.load(base / "patched/scale731/best.npy"),
    "555": np.load(out / "policy555.npy"),
}
models.update(np.load(__import__("pathlib").Path(__file__).with_name("pool.npz")))
cases = batch(np.random.default_rng(38276))
scores = np.array([pair(p, cases) for p in models.values()])
rank = 1 + (-scores).argsort(axis=0).argsort(axis=0)
w = csv.writer(__import__("sys").stdout, lineterminator="\n")
w.writerow(["policy", "legacy", "fixed", "old_rank", "new_rank"])
for name, x, k in zip(models, scores, rank):
    w.writerow([name, *x, *k])
