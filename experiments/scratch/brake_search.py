"""在独立 CPU 物理世界滚动搜索全部策略参数，按实际响应与停车计分。"""

import json
import sys
import time
from multiprocessing import Pool

import numpy as np

from joystick import gesture
from objects import domain, floor_family
from world import alive, out, run


def tasks(seed, round, revision=0):
    r = np.random.default_rng(seed + round * 131)
    jobs = []
    for k in range(10):
        c = floor_family(domain(r, 1), r)
        c[0] = [1.071, -0.961][k] if k < 2 else r.uniform(-0.013, 0.013)
        c[11] = r.uniform(7.8, 8.23)
        if k < 2:
            u = np.zeros((590, 7), "f")
        elif k < 6:
            u = np.zeros((544, 7), "f")
            f = [0.065, 0.14, 0.30, 0.6][k - 2] * r.choice([-1, 1])
            n = r.integers(88, 160) if k < 5 else r.integers(168, 238)
            if k == 2 and round % 2:
                f = 0.034 * np.sign(f)
            if k == 4 and round % 2:
                f = 0.22 * np.sign(f)
            u[45 : 45 + n, 0] = f
            if k in (3, 5) and round % 3 == 0:
                u[45 : 45 + n, 1] = r.uniform(0.38, 1.9) * r.choice([-1, 1])
        else:
            sty = [
                "reverse",
                "corner",
                "tap",
                "square",
                "curve",
                "spin",
                "slalom",
                "double",
                "roll",
                "release_turn",
                "cross",
                "feather",
            ][(4 * round + k - 6) % 12]
            u = gesture(r, sty, 732)
        jobs.append((c, u))
    if revision:
        if revision == 3:
            # 仅更新命令输入权重时，静止和起立没有非零摇杆，不重复评估。
            return jobs
        for i in range(8 if revision == 4 else 4):
            r = np.random.default_rng(
                (60210 + ((round * 4 + i) % 36))
                if i < 2
                else seed * 180 + round * 7 + i
            )
            c = domain(r, 1)
            c[0] = 1.071 if i % 2 else -0.961
            c[2] = r.uniform(0.6, 0.78)
            c[11] = r.uniform(8.0, 8.22)
            c[7] *= 0.5
            c[21] = r.uniform(-0.025, 0.009)
            if i >= 2:
                floor_family(c, r)
            jobs.append((c, np.zeros((480, 7), "f")))
        if revision == 4:
            c = floor_family(domain(r, 1), r)
            c[0] = 1.071
            jobs.append((c, np.zeros((640, 7), "f")))
    return jobs


def loss(t, n, j, revision):
    if not alive(t, n):
        return 36 + 10 * (1 - len(t) / n)
    x, v, w = t[:, 17], t[:, 18], t[:, 20]
    if j < 2 or j >= 10:
        return (
            8 * np.ptp(x)
            + 0.5 * abs(v).max()
            + 0.5 * np.log1p(90 * np.ptp(x[-130:]))
            + 12 * abs(v[-110:]).mean()
        )
    f, z = t[:, 1], t[:, 2]
    iq = t[:, 13:15]
    a = (f != 0) | (z != 0)
    start, end = np.flatnonzero(a)[[0, -1]]
    h = end + 1
    err = 1.25 * np.log1p(abs(v - f) / (0.038 + 0.18 * abs(f))) + 0.68 * np.log1p(
        abs(w - z) / (0.18 + 0.1 * abs(z))
    )
    cost = err[a].mean() + 0.06 * (iq**2).mean()
    for ref, signal, weight in [(f, v, 2.2), (z, w, 0.9)]:
        if ref @ ref > 0.005:
            gain = ref @ signal / (ref @ ref)
            cost += weight * abs(gain - 1)
            if j < 6:
                cost += 1.4 * abs(signal[end - 34 : h].mean() / ref[end] - 1)
        else:
            cost += 0.45 * np.log1p(np.std(signal[a]) / (0.02 if weight > 1 else 0.12))
    # 按请求量归一，防止模型仅凭拒动拿到短刹距。
    scale = 0.018 + 0.24 * max(abs(f))
    dist = abs(x[h:] - x[h]).max()
    travel = 0.005 * abs(v[h:]).sum()
    late = 0.005 * abs(v[h + 105 :]).sum()
    cost += (0.68 * dist + 0.85 * travel + 1.4 * late) / scale
    cost += 0.85 * np.log1p(abs(v[-90:]).mean() / 0.005)
    cost += 0.52 * np.log1p(abs(t[-90:, 4]).mean() / 0.035) + 0.42 * np.log1p(
        abs(w[-90:]).mean() / 0.035
    )
    cost += 0.28 * np.log1p(np.abs(np.diff(t[:, 11:13], axis=0)).mean() / 0.05)
    cost += 0.45 * abs(w[h:]).sum() * 0.005 / (0.045 + 0.15 * abs(z).max())
    if revision:
        if revision >= 3 and f @ f > 0.005:
            cost += 4 * max(0, 0.83 - f @ v / (f @ f)) + 2 * max(0, f @ v / (f @ f) - 1)
            if j < 6:
                cost += 3 * abs(1 - v[end - 44 : h].mean() / f[end])
        cost += 0.8 * np.log1p(np.ptp(x[-160:]) / 0.004) + 0.65 * np.log1p(
            abs(v[h + 80 :]).mean() / 0.015
        )
    return cost


def grade(args):
    p, data, mode, revision = args
    vals = []
    steps = 0
    for j, (c, u) in enumerate(data):
        y = run(p, c, u, mode=mode)[0]
        steps += len(y)
        vals.append(loss(y, len(u), j, revision))
    return np.mean(vals) + 0.14 * max(vals), steps


def train(name, src, seed, loops, mode=4, revision=0):
    d = out / name
    d.mkdir(exist_ok=True)
    r = np.random.default_rng(seed)
    start = time.monotonic()
    mu = np.load(out / src)
    sd = np.full_like(mu, 0.0013)
    sd[:32] = 0.004
    sd[[0, 1, 2, 3, 4, 11, 21, 22, 23, 24, 28]] = [
        0.031,
        0.034,
        0.068,
        0.044,
        0.026,
        0.038,
        0.027,
        0.044,
        0.04,
        0.022,
        0.031,
    ]
    if revision:
        sd *= 0.42 if revision == 1 else 0.64
    if revision == 3:
        sd.fill(0)
        for i in [3, 6]:
            sd[i::16][:2] = 0.048 if i == 3 else 0.028
            sd[32 + i : 32 + 16 * (32 + 96) : 16] = 0.013
    if revision == 4:
        sd *= 0.67
    valid = [tasks(53370, i, revision) for i in range(4)]
    steps = 0
    best = np.inf
    with Pool(8) as pool:
        for g in range(loops + 1):
            if g % 5 == 0:
                a = pool.map(grade, [(mu, b, mode, revision) for b in valid])
                score = np.mean([x[0] for x in a])
                np.save(d / f"g{g:03}.npy", mu)
                if score < best:
                    best = score
                    np.save(d / "best.npy", mu)
                print(
                    name,
                    g,
                    steps,
                    round(time.monotonic() - start, 2),
                    round(score, 5),
                    round(best, 5),
                    flush=True,
                )
                np.savez(
                    d / "partial.npz",
                    mu=mu,
                    g=g,
                    sd=sd,
                    rng=json.dumps(r.bit_generator.state),
                    steps=steps,
                )
                (d / "partial.npz").replace(d / "latest.npz")
            if g == loops:
                break
            batch = tasks(seed, g, revision)
            z = r.standard_normal((8, len(mu))).astype("f")
            pop = mu + np.vstack((z, -z)) * sd
            pop[0] = mu
            a = pool.map(grade, [(p, batch, mode, revision) for p in pop])
            elite = np.argsort([x[0] for x in a])[:4]
            steps += sum(x[1] for x in a)
            if revision:
                scores = np.array([x[0] for x in a])
                accepted = elite[scores[elite] < scores[0]]
                if len(accepted):
                    mu += 0.76 * (np.mean(pop[accepted], axis=0) - mu)
            else:
                mu += 0.78 * (np.mean(pop[elite], axis=0) - mu)
            sd *= 0.986 if revision else 0.978


if __name__ == "__main__":
    train(*sys.argv[1:3], *map(int, sys.argv[3:]))
