"""对实车过渡过程中的有效倾角偏差和停车漂移做第二轮纯 CEM。"""

import sys

import numpy as np

from bias import bias_case
from cem import reward
from evaluate import actor
from scale import scaled
from sim import out, run


def scenes(seed):
    rng = np.random.default_rng(seed)
    for i in range(7):
        c = bias_case(rng.uniform(-0.047, 0.035))
        c[2] = rng.uniform(0.51, 0.82)
        c[3] = rng.uniform(0.9, 1.06)
        c[5:7] = [rng.uniform(0.2, 1.0), rng.integers(2, 6)]
        c[8:11] = [
            rng.uniform(0.18, 0.82),
            rng.uniform(0.03, 0.095),
            rng.uniform(-3, 3),
        ]
        c[15] = rng.uniform(0.09, 0.13)
        u = np.zeros((740, 2), "f")
        if i < 2:
            c[7] = (-1 if i == 0 else 1) * rng.uniform(0.03, 0.05)
        if i == 2:
            u[60:400, 0] = 0.145
            u[130:350, 1] = -0.44
        if i == 3:
            u[90:480, 0] = -0.068
        if i == 4:
            u[60:550, 0] = (
                np.sign(np.sin(np.arange(490) * 0.005 * rng.uniform(6, 13))) * 0.12
            )
        if i >= 5:
            c[0] = 1.071 if i == 5 else -0.961
            c[2] = rng.uniform(0.48, 0.68)
        yield c, u


def merit(p, batch):
    total = []
    for i, (c, u) in enumerate(batch):
        y = run(c, u, p)
        r = reward(y, len(u))
        if len(y) != len(u):
            r -= 5
        v = y[:, 18]
        cmd = y[:, 1]
        if i < 2:
            r -= 3.5 * np.tanh((np.ptp(y[:, 17]) / 0.045) ** 2)
        if i in (2, 3):
            r -= 2 * min(1.0, abs(v @ cmd / max(0.01, cmd @ cmd) - 1.0))
        if i >= 5:
            if abs(y[-1, 3]) > 0.22 or np.ptp(y[:, 17]) > 0.4:
                r -= 4
            r -= 0.16 * np.mean(y[:, 13:15] ** 2)
        total.append(r)
    return np.mean(total) + 0.14 * min(total)


if __name__ == "__main__":
    seed = int(sys.argv[1])
    rng = np.random.default_rng(seed)
    outdir = out / f"park{seed}"
    outdir.mkdir(exist_ok=True)
    parent = actor("scale731")[0]
    center = np.zeros(15)
    std = np.full(15, 0.09)
    std[6] = 0.48
    val = list(scenes(47136))
    best = -1e5
    for i in range(15):
        batch = list(scenes(seed * 100 + i))
        ps = rng.normal(center, std, (16, 15)).clip(-1, 1.9)
        ps[0] = center
        rank = np.argsort([merit(scaled(parent, p), batch) for p in ps])[::-1]
        elite = ps[rank[:4]]
        center += 0.65 * (elite.mean(0) - center)
        std += 0.35 * (np.maximum(0.028, elite.std(0)) - std)
        for x in [center, elite[0]]:
            p = scaled(parent, x)
            s = merit(p, val)
            if s > best:
                best = s
                np.save(outdir / "best.npy", p)
        np.savez(outdir / "latest.npz", center=center, sigma=std, epoch=i)
        print(i, best, center[6], flush=True)
