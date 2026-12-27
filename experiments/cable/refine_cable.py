"""按真实闭环回报探索全网络参数，再将保留点送回循环 PPO。"""

import sys
import time
from multiprocessing import Pool

from engine import model, np, out, run, status
from scenes import scene


def batch(seed, j, revision):
    rows = []
    for k in range(12):
        r = np.random.default_rng(seed + j * 29 + k)
        n = 535 if k < 2 else 1010
        c, u = scene(seed + j * 29 + k, k, n, revision)
        if k < 2:
            c[2] = r.uniform(0.49, 0.73)
            u[:] = 0
        elif k < 10:
            u[:] = 0
            aug = 1 if (j + k) % 2 else -1
            w = r.choice([-1, 1]) * 0.48 if k in (5, 8) else 0
            speed = [0.04, 0.10, 0.15, 0.15, 0.25, 0.5, 0.13, 0.09][k - 2]
            end = 320 if k not in (3, 8) else 195
            u[100:end, :2] = [speed * aug, w]
            if k == 8:
                u[195:305, 0] = -speed * aug
            u[:, 12:14] = [r.uniform(0.018, 0.082), r.uniform(-0.028, 0.028)]
            force = r.uniform(0.055, 0.124) * (-1) ** (j // 2 + k)
            if k in (2, 6):
                u[260:722, 6] = force
            if k in (3, 4):
                u[415:, 6] = force
            if k == 5:
                u[:, 6] = force
            if k == 9:
                u[:, 7:12] = [1, 0, 0.045, 1.2, 0.055]
                u[:, 14] = 0.1
            if revision:
                c[21] = r.uniform(-0.021, 0.021)
                if k in (2, 3, 4, 5, 8, 9):
                    u[:, 6] = 0
                    u[r.choice([0, 180, 320, 420]) : r.choice([855, 1009]), 6] = (
                        r.choice([-0.07, 0.07, 0.105])
                    )
                    u[:, 12] = r.uniform(0.025, 0.063)
        if revision >= 2 and 2 <= k < 10:
            # cableA 复现点：逆牵引方向短行程几乎不走，入刹速度比基线低。
            c[21] = r.uniform(-0.014, 0.014)
            u[:] = 0
            v = [0.10, 0.15, 0.15, 0.15, 0.30, 0.6, 0.095, 0.11][k - 2]
            n = [120, 220, 220, 220, 230, 285, 118, 150][k - 2]
            u[70 : 70 + n, 0] = v * aug
            if k == 8:
                u[90:170, 1] = 0.38 * aug
            u[:, 12] = r.uniform(0.03, 0.056)
            if k in (2, 3, 4, 5, 8, 9):
                u[:672, 6] = r.uniform(0.054, 0.112) * (-aug if k in (2, 3, 8) else aug)
                if k == 5:
                    u[:256, 6] = 0
                if k == 9:
                    u[388:666, 6] *= -1
        rows.append((c, u))
    return rows


def grade(args):
    p, cfg, b, rev = args
    costs = []
    total = 0
    for i, (c, u) in enumerate(b):
        y, x, h = run(p, c, u, cfg)
        total += len(y)
        if status(y, len(u)) != "time":
            costs.append(150)
            continue
        f, w = y[:, 1], y[:, 2]
        v = y[:, 18]
        z = y[:, 20]
        cost = 0.45 * np.log1p(np.std(y[-100:, 4]) / 0.04) + 0.65 * np.log1p(
            np.std(y[-100:, 13]) / 0.12
        )
        if i < 2:
            cost += (
                10 * np.ptp(y[:, 17])
                + 2 * abs(v).max()
                + 4 * max(0, abs(y[:, 4]).max() - 9)
                + 4 * max(-np.sign(c[0]) * y[:, 3])
            )
        else:
            moving = (f != 0) | (w != 0)
            end = np.flatnonzero(moving)[-1] + 1 if moving.any() else 300
            if f @ f > 0.001:
                gain = v @ f / (f @ f)
                cost += 9 * abs(gain - (0.46 if i in (3, 8) else 0.83))
                if i < 10:
                    cost += 6 * abs(1 - v[end - 36 : end].mean() / f[end - 1])
            if w @ w > 0.001:
                cost += 3 * abs(1 - z @ w / (w @ w))
            if moving.any():
                cost += (
                    3 * np.mean(abs(v[moving] - f[moving])) / (abs(f).max() + 0.04)
                    + np.mean(abs(z[moving] - w[moving])) / 0.2
                )
            s = y[end:, 17] - y[end, 17]
            scale = 0.025 + 0.18 * abs(v[end])
            cost += 1.4 * abs(s).max() / scale
            cost += 2 * np.log1p(
                np.sum(abs(v[end + 85 :])) * 0.005 / 0.022
            ) + 3 * np.log1p(np.ptp(s[135:]) / 0.014)
            cost += 1.8 * np.log1p(
                np.mean(abs(v[end + 145 :])) / 0.006
            ) + 0.65 * np.log1p(np.mean(abs(z[end + 90 :])) / 0.045)
            cost += 0.45 * abs(y[end, 11:13].mean() - y[end - 1, 11:13].mean())
            if rev:
                cost += 2 * np.log1p(
                    np.mean(abs(v[end + 90 : end + 300])) / 0.011
                ) + 2.4 * max(0, abs(v[end]) - abs(f).max()) / (0.08 + abs(f).max())
        if rev >= 2 and 2 <= i < 10:
            sign = np.sign(f[90])
            speed = abs(f[90])
            cost += 13 * abs(
                (v[70:end] * sign).mean() / speed - (0.53 if i in (2, 8, 9) else 0.86)
            )
            cost += 13 * abs(v[end] * sign / speed - (1 if speed > 0.26 else 1.13))
            cost += 8 * abs(v[end - 56 : end].mean() * sign / speed - 1.04)
            cost += 1.4 * max(
                0, abs(y[end, 11:13].mean() - y[end - 1, 11:13].mean()) - 1
            )
        costs.append(cost)
    return np.mean(costs) + 0.12 * max(costs), total


def train(name, src, seed, loops, rev):
    mu, cfg = model(src)
    d = out / name
    d.mkdir(exist_ok=True)
    cfg.save(d)
    r = np.random.default_rng(seed)
    steps = 0
    best = np.inf
    scale = np.full_like(mu, 0.00065)
    n = cfg.dim
    scale[: n * 2] = 0.002
    scale[[0, 4, 8, 9, 11, 15, 16, n + 5, n + 10, n + 12]] = [
        0.011,
        0.017,
        0.021,
        0.032,
        0.037,
        0.023,
        0.023,
        0.018,
        0.024,
        0.022,
    ]
    if n >= 22:
        scale[20] = 0.07
        scale[n + 21] = 0.036
    if n == 26:
        scale[22:26] = [0.022, 0.004, 0.027, 0.004]
    if rev:
        scale *= 0.58
    if rev >= 2:
        scale *= 0.3
        scale[[9, 11, 20]] = [0.038, 0.04, 0.022]
        scale[n + 10] = 0.016
        for k in [9, 11, 20]:
            scale[2 * n + k : 130 * n : n] = 0.008
    valid = [batch(63418, j, rev) for j in range(3)]
    start = time.monotonic()
    with Pool(8) as pool:
        for j in range(loops + 1):
            if j % 5 == 0:
                score = np.mean(
                    [x[0] for x in pool.map(grade, [(mu, cfg, b, rev) for b in valid])]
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
                    *np.round(mu[[4, 8, 9, 11, 20]], 4),
                    flush=True,
                )
            if j == loops:
                break
            q = r.normal(size=(8, len(mu))).astype("f")
            pop = mu + np.vstack((q, -q)) * scale
            pop[0] = mu
            data = batch(seed * 100, j, rev)
            g = pool.map(grade, [(p, cfg, data, rev) for p in pop])
            steps += sum(x[1] for x in g)
            scores = np.array([x[0] for x in g])
            idx = scores.argsort()[:3]
            better = idx[scores[idx] < scores[0]]
            if len(better):
                mu += 0.75 * (pop[better].mean(0) - mu)
            scale *= 0.978


if __name__ == "__main__":
    train(*sys.argv[1:3], *map(int, sys.argv[3:]))
