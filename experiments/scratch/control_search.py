"""在全参数搜索中交替低速、稳态偏力和两个支撑初态。"""

import json
import os
import sys
import time

import numpy as np

from assess import model
from commands import counts
from objects import floor_family
from world import alive, domain, out, run


def design(seed, dr, rev):
    for j in range(10):
        r = np.random.default_rng(seed * 13 + j)
        c = domain(r, dr)
        c[0] = 1.071 if j == 0 else -0.961 if j == 1 else r.uniform(-0.015, 0.015)
        if dr:
            c[2] = r.uniform(0.59, 0.79)
            c[21] = r.uniform(-0.021, 0.008) if j % 2 else r.uniform(-0.007, 0.018)
            c[7] *= 0.35
            c[19] *= 0.8
            c[11] = r.uniform(7.95, 8.24)
        u = np.zeros((680 if j < 3 else 520, 7), "f")
        s = r.choice([-1, 1])
        if j == 2:
            u[165:188, 6] = 0.65 * s
        if j in (3, 4, 5, 6, 7, 8):
            amp = [0.01, 0.026, 0.065, 0.14, 0.21, 0.6][j - 3]
            u[45:300, 0] = amp * (s if j != 4 else -s)
        if j in (6, 7, 8, 9):
            u[88:326, 1] = [0.3, 1.1, 1.8, 0.35][j - 6] * r.choice([-1, 1])
        if rev:
            c[19] = r.uniform(0.0002, 0.0006)
            c[30:32] = r.uniform(0.009, 0.029, 2)
            if j == 2:
                u[392:413, 4:6] = 0.26 * s
            if j == 6:
                u[215:350, 0] = -0.065 * s
        if rev == 2:
            if dr:
                floor_family(c, r)
            if j in [2, 3, 4, 5, 7, 8]:
                u[:] = 0
                v = {2: 0.008, 3: 0.017, 4: 0.04, 5: 0.065, 7: 0.13, 8: 0.35}[j]
                u[40:245, 0] = v * s
                if j == 7:
                    u[60:235, 1] = 0.52 * s
                if j == 8:
                    u[90:260, 1] = 1.3
            if j == 6:
                u[:] = 0
                u[125:147, 4:6] = 0.31 * s
        yield c, u


def quality(t, n, j, rev):
    if not alive(t, n):
        return -12 + len(t) / n
    x = t[:, 17]
    v = t[:, 18]
    w = t[:, 20]
    q = t[:, 13:15]
    cost = 0.1 * (q * q).mean()
    if j < 2:
        cost += np.ptp(x) * 7 + abs(v).max() * 0.35
    if j >= 3 or (rev == 2 and j == 2):
        for cmd, y, scale in [(t[:, 1], v, 0.035), (t[:, 2], w, 0.15)]:
            cost += np.log1p(abs(y - cmd) / scale).mean()
            if cmd @ cmd > 0.001:
                g = cmd @ y / (cmd @ cmd)
                mask = (cmd != 0) & (np.arange(n) > 175)
                cost += 1.0 * min(1.5, abs(0.94 - g)) + 0.7 * min(
                    2, abs(1 - cmd[mask] @ y[mask] / (cmd[mask] @ cmd[mask]))
                )
                cost += 0.35 * np.log1p(np.std(y[mask] - cmd[mask]) / scale)
    tail = t[-126:]
    cost += 0.88 * np.log1p(np.ptp(tail[:, 17]) / 0.004) + 0.75 * np.log1p(
        np.mean(abs(tail[:, 18])) / 0.007
    )
    cost += 0.58 * np.log1p(np.std(tail[:, 4]) / 0.035) + 0.33 * np.log1p(
        np.mean(abs(tail[:, 20])) / 0.055
    )
    if rev:
        cost += 0.6 * np.log1p(np.mean(abs(np.diff(t[:, 11:13], axis=0))) / 0.045)
    if rev == 2:
        if j in [2, 3, 4, 5, 7, 8]:
            target = t[40, 1]
            done = (t[245, 17] - t[40, 17]) / (1.025 * target)
            cost += 2.8 * min(abs(done - 0.89), 2)
            cost += 1.45 * min(2, abs((t[240, 17] - t[145, 17]) / (0.475 * target) - 1))
            cost += min(2, np.ptp(t[350:, 17]) / 0.016)
        if j < 2:
            cost += 4 * max(0, np.ptp(x) - 0.29)
    return 10 - cost


def search(name, parent, seed, dr, loops, rev=0):
    path = out / name
    path.mkdir(exist_ok=True)
    mu = np.load(out / parent)
    h, w, mirror, mode = model(parent)
    if dest_mode := model(name)[3]:
        mode = dest_mode
    r = np.random.default_rng(seed)
    sd = np.full_like(mu, 0.0016 if not rev else 0.0012)
    sd[:32] = 0.006
    sd[[0, 1, 2, 3, 4, 11, 21, 22, 23, 24, 28]] = 0.042 if not rev else 0.03
    if rev == 2:
        sd[:32] = 0.009
        sd[[0, 1, 2, 3, 4, 11, 21, 22, 23, 24, 28]] = 0.052
    stats = np.zeros((2, 12), "i8")
    start = time.monotonic()
    best = -1e9
    val = [*design(10301, 1, rev), *design(10323, 2 if rev == 2 else 0, rev)]

    def evaluate(p, data, save):
        scores = []
        for k, (c, u) in enumerate(data):
            y = run(p, c, u, h, w, mirror, mode)[0]
            scores.append(quality(y, len(u), k % 10, rev))
            if save:
                stats[0] += counts(u)
                stats[1] += counts(u[: len(y)])
        return np.mean(scores) + 0.16 * np.min(scores)

    for g in range(loops + 1):
        if g % 4 == 0 or g == loops:
            score = evaluate(mu, val, False)
            if score > best:
                best = score
                np.save(path / "best.npy", mu)
            np.save(path / f"g{g:03}.npy", mu)
            print(
                name,
                g,
                stats[1, 0],
                round(time.monotonic() - start, 3),
                round(score, 4),
                round(best, 4),
                flush=True,
            )
            np.savez(
                path / "next.npz",
                g=g,
                mu=mu,
                sd=sd,
                stats=stats,
                rng=json.dumps(r.bit_generator.state),
            )
            os.replace(path / "next.npz", path / "latest.npz")
        if g == loops:
            break
        data = list(design(seed * 80 + g, dr if g % 4 or rev == 2 else 0, rev))
        x = r.normal(size=(6, len(mu))).astype("f")
        pop = mu + np.vstack((x, -x)) * sd
        pop[0] = mu
        elite = np.argsort([evaluate(p, data, True) for p in pop])[-3:]
        mu += 0.7 * (pop[elite].mean(0) - mu)
        sd *= 0.98


if __name__ == "__main__":
    search(*sys.argv[1:3], *map(int, sys.argv[3:]))
