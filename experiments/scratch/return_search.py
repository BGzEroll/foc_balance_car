"""按支撑起立和有持续偏力的长松杆回合训练。末段使用绝对速度，保留匀速漂移。"""

import sys
import time
from multiprocessing import Pool

import numpy as np

from gentle import episodes, rise
from objects import domain, floor_family
from world import alive, out, run


def tasks(seed, j):
    batch = episodes(seed, j, 6, 0.45)
    r = np.random.default_rng(seed * 1024 + j)
    for i in range(6):
        c = floor_family(domain(r, 1), r)
        c[6] = [4, 5, 6, 4, 5, 5][i]
        c[21] = r.uniform(0.009, 0.023) * (-1) ** (j // 2 + i)
        c[22] = r.uniform(0.055, 0.145) * (-1) ** (j + i)
        v = [0.09, 0.15, 0.21, 0.34, 0.6, 0.13][i]
        u = np.zeros((1090, 7), "f")
        u[80 : 80 + [105, 220, 116, 248, 295, 195][i], 0] = v * (-1) ** (j // 4 + i)
        if i == 5:
            u[170:275, 0] *= -1
            u[110:260, 1] = r.choice([1, -1]) * 0.65
        batch.append((c, u))
    return batch


def grade(args):
    p, batch, mode = args
    scores = []
    steps = 0
    for i, (c, u) in enumerate(batch):
        y = run(p, c, u, mode=mode)[0]
        steps += len(y)
        if not alive(y, len(u)):
            scores.append(110)
            continue
        v = y[:, 18]
        if i < 6:
            r, o, s, x, vmax, t, iq, d = rise(y, c[0])
            score = (
                0.18 * r
                + 8 * o
                + 1.7 * s
                + 11 * x
                + 4 * max(0, r - 9)
                + 80 * (o > 0.71 or not t)
            )
        else:
            end = np.flatnonzero(u[:, 0])[-1] + 1
            f = u[:, 0]
            amp = max(abs(f))
            gain = v @ f / (f @ f)
            scale = 0.02 + 0.20 * amp
            z = y[end:, 17] - y[end, 17]
            score = 7 * abs(gain - (0.83 if i not in [0, 2, 5] else 0.5))
            score += 6 * abs(np.mean(v[end - 32 : end]) / f[end - 1] - 1)
            score += (
                1.8 * abs(z).max() / scale + 1.5 * np.abs(v[end:]).sum() * 0.005 / scale
            )
            score += 2.6 * np.log1p(np.ptp(z[170:]) / 0.01) + 3 * np.log1p(
                np.mean(abs(v[end + 150 :])) / 0.005
            )
            score += np.log1p(y[-220:, 4].std() / 0.032) + np.log1p(
                y[-220:, 13].std() / 0.1
            )
            if i == 5:
                score += 2 * np.mean(abs(y[:, 20] - u[:, 1]))
        if mode == 6 and i >= 6:
            score += 4 * abs(v[end + 100 :]).sum() * 0.005 / scale
            score += 6 * abs(gain - (0.84 if i not in (0, 2, 5) else 0.5))
        scores.append(score)
    return np.mean(scores) + 0.1 * max(scores), steps


def train(name, parent, seed):
    d = out / name
    d.mkdir(exist_ok=True)
    mode = 6 if name.startswith("park") else 5
    mu = np.load(out / parent)
    r = np.random.default_rng(seed)
    start = time.monotonic()
    steps = 0
    best = np.inf
    sd = np.full_like(mu, 0.00045)
    sd[:32] = 0.001
    sd[[0, 1, 2, 3, 4, 9, 11, 13]] = [
        0.013,
        0.016,
        0.024,
        0.036,
        0.031,
        0.008,
        0.016,
        0.006,
    ]
    sd[36:2080:16] = 0.008
    if mode == 6:
        sd *= 0.6
        sd[4] = 0.035
    val = [tasks(6144, j) for j in range(4)]
    with Pool(8) as pool:
        for j in range(56):
            if j % 5 == 0:
                score = np.mean(
                    [v[0] for v in pool.map(grade, [(mu, b, mode) for b in val])]
                )
                np.save(d / f"g{j:03}.npy", mu)
                if score < best:
                    best = score
                    np.save(d / "best.npy", mu)
                print(
                    name,
                    j,
                    steps,
                    round(time.monotonic() - start, 2),
                    round(score, 4),
                    round(best, 4),
                    *np.round(mu[:5], 3),
                    flush=True,
                )
            if j == 55:
                break
            a = r.normal(size=(8, len(mu))).astype("f")
            pop = mu + sd * np.vstack((a, -a))
            pop[0] = mu
            batch = tasks(seed, j)
            q = pool.map(grade, [(p, batch, mode) for p in pop])
            steps += sum(x[1] for x in q)
            s = np.array([x[0] for x in q])
            good = np.argsort(s)[:3]
            good = good[s[good] < s[0]]
            if len(good):
                mu += 0.79 * (pop[good].mean(0) - mu)
            sd *= 0.974


if __name__ == "__main__":
    train(*sys.argv[1:3], int(sys.argv[3]))
