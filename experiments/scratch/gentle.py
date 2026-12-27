"""从刹车候选继续按回报搜索，优先减小起立过冲与轮地滑移。"""

import sys
import time
from multiprocessing import Pool

import numpy as np

from brake_search import loss, tasks
from objects import domain, floor_family
from world import alive, out, run


def episodes(seed, j, n, low=0.43):
    rng = np.random.default_rng(seed * 100 + j)
    batch = []
    for i in range(n):
        c = floor_family(domain(rng, 1), rng)
        c[0] = (1.07 if i % 2 else -0.96) + rng.uniform(-0.017, 0.017)
        c[2] = rng.uniform(
            *[(low, low + 0.065), (0.54, 0.625), (0.62, 0.80)][(i // 2) % 3]
        )
        c[11] = rng.uniform(7.82, 8.24)
        batch.append((c, np.zeros((404, 7), "f")))
    return batch


def rise(y, angle):
    sign = np.sign(angle)
    v = y[:, 18]
    rate = abs(y[:, 4])
    iq = y[:, 11:13]
    peak = rate.max()
    overshoot = max(0, np.max(-sign * y[:, 3]))
    slip = max(abs(v - y[:, 8]))
    return (
        peak,
        overshoot,
        slip,
        np.ptp(y[:, 17]),
        max(abs(v)),
        np.argmax(y[:, 22]) * 0.005,
        np.mean(abs(iq[:16])),
        np.ptp(y[-100:, 17]),
    )


def measure(arg):
    p, batch, count, weight, style, mode = arg
    scores = []
    n = 0
    for j, (c, u) in enumerate(batch):
        y = run(p, c, u, mode=mode)[0]
        n += len(y)
        if j < count:
            r, o, s, x, v, t, i, d = rise(y, c[0])
            fail = not alive(y, len(u)) or not np.any(y[:, 22])
            z = (
                18 * fail
                + 0.32 * r
                + 4.8 * o
                + 1.5 * min(5, s)
                + 5 * x
                + 1.1 * v
                + 0.36 * i
                + 3 * t
                + 0.68 * np.log1p(d / 0.003)
                + 1.3 * max(0, r - 10)
            )
            if style >= 3:
                z = (
                    25 * fail
                    + 0.08 * r
                    + 4 * o
                    + 3 * min(3, s)
                    + 24 * x
                    + 16 * max(0, x - 0.29)
                    + v
                    + 0.25 * i
                    + 1.3 * t
                    + 0.52 * np.log1p(d / 0.003)
                    + 1.8 * max(0, r - 9)
                )
            scores.append(z)
        else:
            score = loss(y, len(u), j - count + 2, 3)
            if style >= 3 and alive(y, len(u)):
                f = y[:, 1]
                v = y[:, 18]
                end = np.flatnonzero((f != 0) | (y[:, 2] != 0))[-1] + 1
                score += (
                    4 * np.ptp(y[end:, 17]) / (0.03 + abs(v[end]))
                    + 2 * abs(v[end + 80 :]).mean() / 0.05
                )
            scores.append(weight * score)
        if style >= 5 and alive(y, len(u)):
            tail = y[-110:]
            scores[-1] += 2.1 * np.log1p(np.std(tail[:, 4]) / 0.045) + 2 * np.log1p(
                np.std(tail[:, 13:15], axis=0).mean() / 0.14
            )
            if j >= count:
                f = y[:, 1]
                end = np.flatnonzero((f != 0) | (y[:, 2] != 0))[-1] + 1
                scores[-1] += 4 * np.log1p(np.mean(abs(y[end + 55 :, 18])) / 0.015)
                if f @ f > 0.005:
                    scores[-1] += 3 * max(0, 0.69 - f @ y[:, 18] / (f @ f))
        if style >= 7 and alive(y, len(u)):
            if j < count:
                scores[-1] += 10 * max(0, x - 0.35) + 3 * max(0, r - 8)
            else:
                z = y[end:, 17] - y[end, 17]
                scores[-1] += 4 * max(abs(z)) / (0.035 + abs(y[end, 18]) * 0.12)
                scores[-1] += (
                    3
                    * abs(y[end + 70 :, 18]).sum()
                    * 0.005
                    / (0.02 + abs(y[end, 18]) * 0.1)
                )
    return np.mean(scores) + 0.12 * max(scores), n


def train(name, src, seed, loops, style=0):
    d = out / name
    d.mkdir(exist_ok=True)
    rng = np.random.default_rng(seed)
    mu = np.load(out / src)
    sd = np.full_like(mu, 0.001)
    sd[:32] = 0.003
    sd[[0, 1, 2, 3, 4, 5, 8, 9, 11, 21, 22, 24, 28]] = [
        0.032,
        0.04,
        0.042,
        0.031,
        0.019,
        0.015,
        0.013,
        0.022,
        0.04,
        0.024,
        0.022,
        0.014,
        0.016,
    ]
    if style == 1:
        sd *= 0.66
        sd[32 : 32 + 128 * 16 : 16] = 0.015
    if style == 2:
        sd *= 0.33
    if style >= 3:
        sd *= 0.57 if style == 3 else 0.38
        sd[32 : 32 + 128 * 16 : 16] = 0.012
        sd[32 + 1 : 32 + 128 * 16 : 16] = 0.009
    if style >= 5:
        sd[0:5] = [0.019, 0.022, 0.026, 0.026, 0.016]
        sd[[9, 11, 13]] = [0.029, 0.055, 0.018]
        sd[32 + 11 : 32 + 128 * 16 : 16] = 0.012
    mode = 6 if name.startswith("park") else 5 if name.startswith("stop") else 4
    start = time.monotonic()
    n = 0
    best = np.inf

    def cases(k, j):
        data = episodes(k, j, 8) + tasks(k, j, 3)[2:8]
        if style >= 5:
            for i, (c, u) in enumerate(data):
                c[6] = [4, 5, 6, 5, 6, 4, 5, 4, 5, 6, 5, 4, 6, 5][i]
                c[5] = [0.5, 1.1, 0.8, 1.4][(j + i) % 4]
                if style == 6 and i in (2, 11):
                    c[6] = 7
                if style >= 7 and i >= 8:
                    c[21] = 0.021 * (-1) ** (i + j)
                    c[22] = 0.08 * (-1) ** (i + j // 2)
        return data

    valid = [cases(2341, i) for i in range(5)]
    with Pool(8) as pool:
        for j in range(loops + 1):
            if j % 5 == 0:
                vals = pool.map(measure, [(mu, a, 8, 1, style, mode) for a in valid])
                score = np.mean([v[0] for v in vals])
                np.save(d / f"g{j:03}.npy", mu)
                if score < best:
                    best = score
                    np.save(d / "best.npy", mu)
                print(
                    name,
                    j,
                    n,
                    round(time.monotonic() - start, 2),
                    round(score, 5),
                    round(best, 5),
                    *np.round(mu[:5], 3),
                    flush=True,
                )
            if j == loops:
                break
            batch = cases(seed, j)
            z = rng.standard_normal((8, len(mu))).astype("f")
            pop = mu + np.vstack((z, -z)) * sd
            pop[0] = mu
            vals = pool.map(
                measure,
                [
                    (p, batch, 8, 0.65 if j < 20 and style != 2 else 1.05, style, mode)
                    for p in pop
                ],
            )
            n += sum(v[1] for v in vals)
            costs = np.array([v[0] for v in vals])
            elite = np.argsort(costs)[:3]
            improve = elite[costs[elite] < costs[0]]
            if len(improve):
                mu += 0.82 * (pop[improve].mean(0) - mu)
            sd *= 0.983


def verify(arg):
    name, j, low = arg
    p = np.load(out / name)
    res = []
    for c, u in episodes(171516, j, 6, low):
        y = run(
            p,
            c,
            u,
            mode=(
                6 if name.startswith("park") else 5 if name.startswith("stop") else 4
            ),
        )[0]
        res.append(
            [c[0], c[2], int(alive(y, len(u)) and np.any(y[:, 22])), *rise(y, c[0])]
        )
    return res


if __name__ == "__main__":
    if sys.argv[1] == "gate":
        with Pool(8) as pool:
            for m in sys.argv[2:]:
                a = np.vstack(pool.map(verify, [(m, j, 0.42) for j in range(10)]))
                np.savetxt(
                    out / (m.replace("/", "_") + ".rise"),
                    a,
                    delimiter=",",
                    header="pitch,mu,ok,rate,overshoot,slip,span,vmax,time,first_iq,last",
                )
                print(
                    m,
                    int(a[:, 2].sum()),
                    *np.round(np.percentile(a[:, 3:9], 90, axis=0), 3),
                    flush=True,
                )
    else:
        train(*sys.argv[1:3], *map(int, sys.argv[3:]))
