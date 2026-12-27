"""按环境回报做参数空间探索，微动和停车分开评价。"""

import argparse
import json
import os
import time

import numpy as np

from commands import counts
from world import alive, domain, out, run


def batch(seed, level, rev):
    result = []
    for j in range(8):
        r = np.random.default_rng(seed * 20 + j)
        c = domain(r, level)
        if j < 2:
            c[0] = [1.071, -0.961][j]
        else:
            c[0] = r.uniform(-0.035, 0.035)
        u = np.zeros((560 if rev else 420, 7), "f")
        sign = r.choice([-1, 1])
        if j == 2:
            u[40:50, 6] = r.uniform(0.4, 1.4) * sign
        if j in (3, 4, 6, 7):
            a = [0.01, 0.065, 0.18, 0.44][[3, 4, 6, 7].index(j)]
            u[30:260, 0] = sign * a * r.uniform(0.72, 1.25)
        if j in (5, 6, 7):
            u[65:285, 1] = sign * [0.32, 0.78, 1.44][j - 5] * r.choice([-1, 1])
        if rev and j == 2:
            u[230:248, 4:6] = sign * r.choice([0.18, 0.3])
        if rev and j == 7:
            u[241:365, 0] *= -1
        if rev and j == 6:
            u[235:340, 0] = -0.12 * sign
        result.append((c, u))
    return result


def grade(y, n, j, rev):
    if not alive(y, n):
        return -15 + 5 * len(y) / n
    v, r = y[:, 18], y[:, 20]
    u, w = y[:, 1], y[:, 2]
    a = y[:, 13:15]
    q = y[:, 11:13]
    loss = (
        1.55 * np.log1p(abs(v - u) / (0.027 + 0.20 * abs(u)))
        + np.log1p(abs(r - w) / (0.095 + 0.24 * abs(w)))
        + 0.04 * (a * a).sum(1)
        + 0.04 * (q.std(0) ** 2).sum()
    ).mean()
    for f, z in ((u, v), (w, r)):
        if f @ f > 0.001:
            gain = f @ z / (f @ f)
            loss += min(2.5, abs(gain - 0.93)) * 1.75
    if j < 2:
        loss += np.ptp(y[:, 17]) * 2 + np.argmax(y[:, 22]) * 0.001
    tail = y[-85:]
    loss += 0.45 * np.log1p(abs(tail[:, 18]).mean() / 0.009) + 0.32 * np.log1p(
        abs(tail[:, 20]).mean() / 0.04
    )
    if rev:
        loss += 0.52 * np.log1p(abs(tail[:, 4]).mean() / 0.06) + 0.5 * np.log1p(
            np.ptp(tail[:, 17]) / 0.004
        )
        loss += 0.35 * np.log1p(np.mean(abs(np.diff(q, axis=0))) / 0.06)
        loss += 0.6 * np.mean(abs(y[:, 8] - v))
    return 7 - loss


def score(p, data, a, stats):
    vals = []
    for j, (c, u) in enumerate(data):
        t = run(p, c, u, a.h, a.w, a.mirror, a.mode)[0]
        vals.append(grade(t, len(u), j, a.rev))
        if stats is not None:
            stats[0] += counts(u)
            stats[1] += counts(u[: len(t)])
    return np.mean(vals) + 0.17 * min(vals)


def train(a):
    r = np.random.default_rng(a.seed)
    p = np.load(out / a.parent)
    dest = out / a.name
    dest.mkdir(exist_ok=True)
    (dest / "config.json").write_text(json.dumps(vars(a)))
    mu = p.copy()
    sigma = np.full_like(p, 0.003)
    sigma[:32] = 0.025
    sigma[[0, 1, 2, 3, 4, 5, 6, 7, 11, 21, 22, 23, 24, 28]] = 0.084
    best = -1e8
    stats = np.zeros((2, 12), "i8")
    start = time.monotonic()
    val = [batch(4747, v, a.rev) for v in [0, 1]]
    for i in range(a.gens + 1):
        if i % 3 == 0 or i == a.gens:
            z = np.mean([score(mu, b, a, None) for b in val])
            np.save(dest / f"g{i:03}.npy", mu)
            if z > best:
                best = z
                np.save(dest / "best.npy", mu)
            print(
                a.name,
                i,
                stats[1, 0],
                round(time.monotonic() - start, 2),
                round(z, 4),
                round(best, 4),
                flush=True,
            )
            np.savez(
                dest / "tmp.npz",
                mu=mu,
                sigma=sigma,
                stats=stats,
                g=i,
                rng=json.dumps(r.bit_generator.state),
            )
            os.replace(dest / "tmp.npz", dest / "latest.npz")
        if i == a.gens:
            break
        data = batch(19300 + a.seed * 100 + i, a.dr if i % 3 else 0, a.rev)
        eps = r.normal(size=(8, len(p))).astype("f")
        pop = mu + sigma * np.vstack([eps, -eps])
        pop[0] = mu
        ranking = np.argsort([score(v, data, a, stats) for v in pop])
        mu += 0.62 * (pop[ranking[-4:]].mean(0) - mu)
        sigma *= 0.964


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("parent")
    for k, v in dict(
        h=32, w=32, mode=0, mirror=1, seed=5101, dr=1, gens=33, rev=0
    ).items():
        ap.add_argument("--" + k, type=int, default=v)
    train(ap.parse_args())
