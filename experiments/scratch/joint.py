"""按同一批起立、单轴松杆、反向和人手风格双轴指令选优。"""

import sys
import time
from multiprocessing import Pool

import numpy as np

from gentle import episodes, rise
from joystick import gesture
from objects import domain, floor_family
from tracks import shapes
from world import alive, out, run


def draw(seed, j):
    data = episodes(seed, j, 6, 0.425)
    rng = np.random.default_rng(seed * 50 + j)
    keys = ["h", "q", "t", "e", "n"]
    for k in range(9):
        c = floor_family(domain(rng, 1), rng)
        c[5] = rng.uniform(0.4, 1.3)
        c[6] = [4, 5, 6, 5, 6, 4, 5, 4, 5][k]
        c[21] = rng.uniform(-0.023, 0.023)
        c[22] = rng.uniform(-0.13, 0.13)
        c[11] = rng.uniform(7.9, 8.2)
        u = np.zeros((560, 7), "f")
        if k < 4:
            key = keys[(k + j) % 5]
            values = [a for name, t, a in shapes() if name == key]
            a = values[rng.integers(len(values))]
            u[55 : 55 + len(a), :2] = a[:, :2]
        elif k < 7:
            amp = [0.135, 0.3, 0.6][k - 4]
            length = [180, 174, 240][k - 4]
            u[55 : 55 + length, 0] = amp
            if j % 3 == 0:
                u[75 : 35 + length, 1] = rng.uniform(0.42, 1.8) * rng.choice([-1, 1])
        else:
            u = gesture(
                rng,
                [
                    "reverse",
                    "curve",
                    "tap",
                    "cross",
                    "roll",
                    "slalom",
                    "corner",
                    "release_turn",
                ][(2 * j + k) % 8],
                790,
            )
        if rng.random() < 0.5:
            u[:, :2] *= -1
        data.append((c, u))
    return data


def grade(args):
    p, batch, mode, tune, refine = args
    loss = []
    steps = 0
    for i, (c, u) in enumerate(batch):
        if tune and i < 6:
            continue
        y = run(p, c, u, mode=mode)[0]
        steps += len(y)
        if not alive(y, len(u)):
            loss.append(160.0)
            continue
        f, w = y[:, 1], y[:, 2]
        v = y[:, 18]
        x = y[:, 17]
        z = y[:, 20]
        tail = y[-100:]
        cost = 1.25 * np.log1p(np.std(tail[:, 4]) / 0.04) + 1.25 * np.log1p(
            np.std(tail[:, 13]) / 0.18
        )
        if i < 6:
            r, o, s, span, vmax, t, iq, d = rise(y, c[0])
            cost += (
                0.16 * r
                + 6 * o
                + 4 * s
                + 10 * span
                + 7 * max(0, r - 9)
                + 9 * max(0, span - 0.43)
            )
            if o > 0.76 or t == 0:
                cost += 85
        else:
            m = (f != 0) | (w != 0)
            start, end = np.flatnonzero(m)[[0, -1]] + [0, 1]
            vmax = max(abs(f))
            wmax = max(abs(w))
            if vmax:
                gain = f @ v / (f @ f)
                cost += 4 * np.mean(abs(v[m] - f[m])) / (vmax + 0.035)
                cost += 6 * abs(gain - (0.65 if i < 10 else 0.86))
                if i in (10, 11, 12):
                    cost += 8 * abs(np.mean(v[end - 45 : end]) / f[end - 1] - 1)
                l = abs(x[end:] - x[end]).max()
                travel = 0.005 * abs(v[end:]).sum()
                scale = 0.025 + 0.17 * vmax
                cost += (
                    3 * l + 2 * travel + 6 * 0.005 * abs(v[end + 80 :]).sum()
                ) / scale
                cost += 5 * max(0, abs(v[end]) - vmax) / vmax
            if tune and vmax:
                cost += 6 * abs(gain - (0.55 if i < 10 else 0.8))
                cost += 4 * max(0, np.max(abs(v[end:])) / (vmax + 0.02) - 1.12)
                if i in (10, 11, 12):
                    cost += 8 * abs(v[end - 15 : end].mean() / f[end - 1] - 1)
                if i in (6, 7, 8, 9):
                    cost += 7 * abs(abs(v[end]) / vmax - 1)
            if wmax:
                cost += 3 * abs(1 - w @ z / (w @ w))
            cost += 1.4 * np.mean(abs(z[m] - w[m])) / (0.15 + wmax)
            cost += 1.4 * np.log1p(abs(tail[:, 18]).mean() / 0.006)
        if refine:
            if i < 6:
                cost += (
                    8 * max(0, r - 8)
                    + 40 * max(0, o - 0.54)
                    + 4 * s
                    + 24 * max(0, span - 0.44)
                )
            elif i in (10, 11, 12):
                cost += 36 * abs(v[end - 48 : end].mean() / f[end - 1] - 1) + 16 * abs(
                    gain - 0.82
                )
        loss.append(cost)
    return np.mean(loss) + 0.12 * max(loss), steps


def measure_rise(args):
    p, batch = args
    for c, u in batch:
        c = c.copy()
        c[2] = max(0.475, c[2])
        y = run(p, c, u, mode=4)[0]
        r, o, s, span, vmax, t, iq, d = rise(y, c[0])
        if not alive(y, len(u)) or not t or o > 0.74 or r > 13 or s > 1.5:
            return False
    return True


def train(name, initial, seed, loops):
    mode = 5 if name.startswith("stop") else 4
    d = out / name
    d.mkdir(exist_ok=True)
    rng = np.random.default_rng(seed)
    mu = np.load(out / initial)
    scale = np.full_like(mu, 0.00085)
    scale[:32] = 0.004
    scale[[0, 1, 2, 3, 4, 9, 11, 13, 21, 22, 24, 28]] = [
        0.013,
        0.018,
        0.021,
        0.024,
        0.011,
        0.021,
        0.027,
        0.008,
        0.013,
        0.024,
        0.012,
        0.017,
    ]
    scale[32:2080:16] = 0.009
    scale[35:2080:16] = 0.008
    tune = name.startswith("holdpad")
    if tune:
        scale.fill(0)
        for idx in [3, 6]:
            scale[idx] = 0.025 if idx == 3 else 0.012
            scale[idx + 16] = 0.009
            scale[32 + idx : 2080 : 16] = 0.012
    constrained = name.startswith("holdfit")
    refine = name.startswith("holdnew") or constrained
    if refine:
        scale *= 0.52
    if constrained:
        scale *= 0.75
        scale[3] *= 1.25
        scale[11] *= 1.4
    fixed = [draw(22378, j) for j in range(5)]
    best = np.inf
    steps = 0
    start = time.monotonic()
    with Pool(8) as pool:
        for j in range(loops + 1):
            if j % 5 == 0:
                q = pool.map(grade, [(mu, b, mode, tune, refine) for b in fixed])
                score = np.mean([x[0] for x in q])
                if score < best:
                    best = score
                    np.save(d / "best.npy", mu)
                np.save(d / f"g{j:03}.npy", mu)
                print(
                    name,
                    j,
                    steps,
                    round(time.monotonic() - start, 2),
                    round(score, 4),
                    round(best, 4),
                    flush=True,
                )
            if j == loops:
                break
            data = draw(seed, j)
            a = rng.normal(size=(8, len(mu))).astype("f")
            pop = mu + scale * np.vstack((a, -a))
            pop[0] = mu
            q = pool.map(grade, [(p, data, mode, tune, refine) for p in pop])
            steps += sum(x[1] for x in q)
            s = np.array([x[0] for x in q])
            good = np.argsort(s)[:3]
            good = good[s[good] < s[0]]
            if len(good):
                nxt = mu + 0.88 * (pop[good].mean(0) - mu)
                if constrained:
                    gates = pool.map(measure_rise, [(nxt, b[:6]) for b in fixed])
                    if not all(gates):
                        continue
                mu = nxt
            scale *= 0.981


if __name__ == "__main__":
    train(*sys.argv[1:3], *map(int, sys.argv[3:]))
