"""从本轮 PPO 检查点继续按回合回报优化，加入实际运动量、轮程范围与静止回摆。"""

import json
import os
import sys
import time

import numpy as np

from assess import model
from commands import counts
from world import alive, domain, out, run


def exercises(seed, revision=0):
    for j in range(8):
        r = np.random.default_rng(seed * 13 + j)
        c = domain(r, 1 + int(revision > 0))
        c[21] = r.uniform(-0.018, 0.018)
        c[0] = [1.071, -0.961][j] if j < 2 else r.uniform(-0.015, 0.015)
        c[2] = r.uniform(0.57, 0.8)
        u = np.zeros((620, 7), "f")
        s = r.choice([-1, 1])
        if j in (2, 3, 4, 5, 6):
            if j != 5:
                u[60:335, 0] = (
                    s * {2: 0.016, 3: 0.065, 4: 0.23, 6: 0.36}[j] * r.uniform(0.75, 1.3)
                )
            if j in (3, 5, 6):
                u[132:345, 1] = r.choice([-1, 1]) * {3: 0.32, 5: 0.55, 6: 1.2}[j]
        if j == 7:
            u[75:100, 4:6] = r.uniform(0.15, 0.42) * s
            u[310:330, 6] = r.uniform(0.4, 1.15)
        if revision and j in (2, 4, 6):
            c[7] *= 0.5
            u[60:208, 0] = s * [0.027, 0.095, 0.33][j // 2 - 1]
            u[260:420, 0] = -u[60, 0]
        yield c, u


def utility(t, n, j, rev):
    if not alive(t, n):
        return -14 + 5 * len(t) / n
    x = t[:, 17]
    v = t[:, 18]
    w = t[:, 20]
    f = t[:, 1]
    z = t[:, 2]
    loss = 0
    if j < 2:
        loss = (
            6 * np.ptp(x)
            + 1.5 * abs(x[-1])
            + 0.5 * abs(v).max()
            + np.argmax(t[:, 22]) * 0.001
        )
    else:
        for a, b, scale in [(f, v, 0.07), (z, w, 0.35)]:
            if a @ a > 0:
                gain = a @ b / (a @ a)
                loss += min(3, abs(gain - 0.94)) * 1.8
            loss += np.mean(np.log1p(abs(a - b) / scale))
    loss += (
        0.5 * np.log1p(abs(v[-125:]).mean() / 0.008)
        + 0.36 * np.log1p(abs(w[-125:]).mean() / 0.045)
        + 0.4 * np.log1p(abs(t[-125:, 4]).mean() / 0.07)
    )
    loss += 0.6 * np.log1p(np.ptp(x[-125:]) / 0.006) + 0.22 * np.log1p(
        np.std(t[-125:, 11:13], axis=0).mean() / 0.08
    )
    if rev:
        loss += 0.45 * np.log1p(
            np.mean(abs(np.diff(t[:, 11:13], axis=0))) / 0.05
        ) + 0.6 * np.log1p(np.std(t[-125:, 4]) / 0.04)
    return 7 - loss


def train(dest, base, seed, gens, rev=0):
    path = out / dest
    path.mkdir(exist_ok=True)
    par = model(base)
    mu = np.load(out / base)
    sigma = np.full_like(mu, 0.0024)
    sigma[:32] = 0.013
    sigma[[0, 1, 2, 3, 4, 11, 21, 22, 23, 24, 28]] = 0.061
    r = np.random.default_rng(seed)
    stats = np.zeros((2, 12), "i8")
    begin = time.monotonic()
    best = -np.inf

    def test(p, data, store):
        a = []
        for j, (c, u) in enumerate(data):
            t = run(p, c, u, *par)[0]
            a.append(utility(t, len(u), j, rev))
            if store:
                stats[0] += counts(u)
                stats[1] += counts(u[: len(t)])
        return np.mean(a) + 0.15 * min(a)

    val = list(exercises(7391, rev))
    for g in range(gens + 1):
        if g % 4 == 0 or g == gens:
            score = test(mu, val, False)
            np.save(path / f"g{g:03}.npy", mu)
            if score > best:
                best = score
                np.save(path / "best.npy", mu)
            print(
                dest,
                g,
                stats[1, 0],
                round(time.monotonic() - begin, 2),
                round(score, 4),
                round(best, 4),
                flush=True,
            )
            np.savez(
                path / "next.npz",
                mu=mu,
                sigma=sigma,
                stats=stats,
                rng=json.dumps(r.bit_generator.state),
            )
            os.replace(path / "next.npz", path / "latest.npz")
        if g == gens:
            break
        data = list(exercises(seed * 1000 + g, rev))
        a = r.normal(size=(7, len(mu))).astype("f")
        samples = mu + sigma * np.vstack((a, -a))
        samples[0] = mu
        elite = np.argsort([test(x, data, True) for x in samples])[-4:]
        mu += 0.72 * (samples[elite].mean(0) - mu)
        sigma *= 0.97


if __name__ == "__main__":
    train(sys.argv[1], sys.argv[2], *map(int, sys.argv[3:]))
