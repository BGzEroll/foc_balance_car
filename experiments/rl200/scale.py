"""纯策略的结构化 CEM。只搜索网络行列和偏置尺度，导出时折回权重。"""

import numpy as np

from cem import scenario
from sim import out, r15, run
from support import objective


def scaled(p, m):
    w = p.copy()
    w[:456].reshape(24, 19)[:] *= np.exp(
        m[[0, 1, 1, 2, 1, 3, 4, 5, 6, 7, 7, 8, 9, 10, 10, 11, 11, 12, 13]]
    )
    w[-50:-2] *= np.exp(m[14])
    return w


def batch(rng):
    result = []
    for i in range(10):
        c, u = scenario(rng, i % 5, 2, 310)
        if i < 6:
            c[0] = 1.071 if i % 2 == 0 else -0.961
            c[1] = 0
            c[2] = rng.uniform(0.45, 0.54) if i < 4 else rng.uniform(0.6, 0.87)
            c[3] = rng.uniform(0.96, 1.09)
            c[5] = rng.uniform(0.16, 1.24)
            c[6] = rng.integers(2, 7)
            c[7] = rng.uniform(-0.045, 0.045)
            u[:] = 0
        else:
            u[:] = 0
            u[25:200, i % 2] = [0.17, 0.85, -0.075, -0.7][i - 6]
        result.append((c, u))
    return result


def score2(p, scenes):
    cs = []
    for i, (c, u) in enumerate(scenes):
        y = run(c, u, p)
        z = objective(y, len(u))
        if i < 6:
            z -= (
                3 * (np.ptp(y[:, 17]) > 0.35)
                + 0.7 * max(abs(y[:, 18]))
                + 0.5 * np.mean(y[:, 13:15] ** 2)
            )
            if len(y) < len(u) or abs(y[-1, 3]) > 0.22:
                z -= 7.0
        else:
            j = i % 2
            gain = y[:, 1 + j] @ y[:, 18 + j] / max(0.01, y[:, 1 + j] @ y[:, 1 + j])
            z -= 2 * min(abs(gain - 0.88), 1.0)
        cs.append(z)
    return np.mean(cs) + 0.15 * min(cs)


def optimize(seed):
    parent = r15()
    rng = np.random.default_rng(seed)
    val = batch(np.random.default_rng(38276))
    folder = out / f"scale{seed}"
    folder.mkdir(exist_ok=True)
    center = np.zeros(15)
    sigma = np.full(15, 0.17)
    best = -1e5
    for g in range(21):
        c = batch(rng)
        samples = rng.normal(center, sigma, (22, 15)).clip(-0.65, 0.65)
        samples[0] = center
        costs = np.array([score2(scaled(parent, m), c) for m in samples])
        elite = samples[costs.argsort()[-5:]]
        center = 0.28 * center + 0.72 * elite.mean(0)
        sigma = 0.68 * sigma + 0.32 * np.maximum(elite.std(0), 0.04)
        for x in (center, elite[-1]):
            p = scaled(parent, x)
            v = score2(p, val)
            if v > best:
                best = v
                np.save(folder / "best.npy", p)
        np.savez(
            folder / "latest.npz",
            center=center,
            sigma=sigma,
            gen=g,
            weights=scaled(parent, center),
        )
        print(seed, g, costs.max(), best, flush=True)


if __name__ == "__main__":
    for seed in (731, 732):
        optimize(seed)
