"""独立随机根，只按环境回报选择线性直连的首批探索。"""

from multiprocessing import Pool

import numpy as np
from objects import nominal

from engine import Config, out, run, status


def grade(arg):
    p, cfg, cases = arg
    scores = []
    steps = 0
    for c, a in cases:
        y = run(p, c, a, cfg)[0]
        steps += len(y)
        if status(y, len(a)) != "time":
            val = -9 + 4 * len(y) / len(a)
        else:
            val = (
                5
                - (
                    abs(y[:, 18] - y[:, 1]) / 0.16
                    + abs(y[:, 20] - y[:, 2]) / 0.9
                    + 0.085 * abs(y[:, 4])
                    + 0.07 * (y[:, 13:15] ** 2).sum(1)
                ).mean()
            )
            for u, v in [(y[:, 1], y[:, 18]), (y[:, 2], y[:, 20])]:
                if u @ u > 0.01:
                    val -= min(2, abs(1 - u @ v / (u @ u)))
        scores.append(val)
    return np.mean(scores) + 0.25 * min(scores), steps


def train(pool, d, seed):
    cfg = Config(d, int(d > 20) * 2)
    dest = out / f"cold{d}_{seed}"
    dest.mkdir(exist_ok=True)
    cfg.save(dest)
    r = np.random.default_rng(seed)
    p = np.r_[
        r.normal(0, 0.014, 2 * d),
        r.normal(0, 0.11, 32 * d),
        r.uniform(-0.14, 0.14, 96 * (d + 34)),
        r.normal(0, 0.015, 128),
    ].astype("f")
    np.save(dest / "random.npy", p)
    ids = [0, 4, 8, 9, 15, 16, d + 5, d + 10, d + 6, d + 7, d + 15, d + 16]
    mu = np.zeros(len(ids))
    sd = np.array(
        [0.85, 0.64, 0.8, 0.65, 0.28, 0.28, 0.67, 0.75, 0.32, 0.32, 0.18, 0.18]
    )
    steps = 0
    best = -1e9
    for g in range(19):
        cases = []
        for k in range(3 if g < 6 else 6):
            c = nominal()
            c[0] = r.uniform(-0.05, 0.05)
            c[1] = r.uniform(-0.2, 0.2)
            n = 160 if g < 5 else 324
            u = np.zeros((n, 17), "f")
            if g >= 2:
                if k == 1:
                    u[25:102, 0] = 0.15
                if k == 2:
                    u[25:115, 1] = -0.7
            if k in (3, 4):
                c[0] = (
                    [1.071, -0.961][k - 3]
                    if g >= 10
                    else (-1) ** k * r.uniform(0.25, 0.52)
                )
                c[1] = 0
            if k == 5:
                u[55:170, :2] = [0.165, -0.69]
            cases.append((c, u))
        choices = r.normal(mu, sd, (48, len(ids)))
        choices[0] = mu
        pop = np.tile(p, (48, 1))
        pop[:, ids] = choices
        grades = pool.map(grade, [(x, cfg, cases) for x in pop])
        steps += sum(t[1] for t in grades)
        elite = np.argsort([t[0] for t in grades])[-7:]
        mu = choices[elite].mean(0)
        sd = 0.35 * sd + 0.65 * np.maximum(0.025, choices[elite].std(0))
        score = grades[elite[-1]][0]
        if g >= 11 and score > best:
            best = score
            np.save(dest / "start.npy", pop[elite[-1]])
        print(dest.name, g, steps, round(score, 4), round(best, 4), flush=True)


if __name__ == "__main__":
    with Pool(10) as pool:
        for seed in [7351, 7352]:
            for d in [20, 22, 26]:
                train(pool, d, seed)
