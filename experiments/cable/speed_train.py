"""固定 C 的零杆路径，镜像扰动策略参数，用 MuJoCo 完整回合回报训练命令投影。"""

import sys
import time
from dataclasses import replace
from multiprocessing import Pool

from engine import model, np, out, run, status
from evaluation import paths


def decks(seed, j, mix=False, load=False):
    rng = np.random.default_rng(seed + j)
    b = []
    for k, f in enumerate([0.025, 0.06, 0.10, 0.15, 0.24, 0.36, 0.48, 0.6, 0.15, 0.6]):
        c = next(paths(k, seed + 10 * j, True))[1]
        c[22] = 0
        sign = (-1) ** (j + k)
        if k < 7:
            f *= rng.uniform(0.75, 1.18)
        if k >= 8:
            c[22] = rng.uniform(-0.04, 0.04)
        end = 750 if k < 8 else 345
        u = np.zeros((end + 420, 17), "f")
        u[90:end, 0] = f * sign
        if k == 8:
            u[120:end, 1] = rng.uniform(-1.2, 1.2)
        if k == 9:
            u[90:210, 0] = -0.28 * sign
        if k == 5:
            u[90:136, 0] *= np.linspace(0, 1, 46)
        if k in (2, 4):
            u[end + 40 :, 6] = sign * rng.choice([-0.08, 0.08])
            u[:, 12] = 0.045
        b.append((c, u, end))
    if mix:
        for k in range(3):
            c = next(paths((j + k) % 16, seed + 30 * j + k, True))[1]
            if k < 2:
                from joystick import gesture

                u = np.zeros((1380, 17), "f")
                u[:, :7] = gesture(rng, "cross", len(u))
                u[:, 0] *= (0.6 if not k else rng.uniform(0.36, 0.6)) / max(
                    abs(u[:, 0])
                )
                b.append((c, u, -1))
            else:
                u = np.zeros((980, 17), "f")
                u[80:575, 0] = rng.choice([-0.04, 0.04, 0.08, -0.08])
                u[:, 6] = -np.sign(u[80, 0]) * rng.uniform(0.025, 0.08)
                u[:, 12] = 0.045
                b.append((c, u, 575))
    if load:
        for i, f in enumerate([0.04, 0.13, 0.58]):
            c = next(paths(i, seed + 17 * j, True))[1]
            c[22] = 0
            u = np.zeros((1230, 17), "f")
            u[90:810, 0] = (-1) ** (i + j) * f
            u[:, 12] = rng.uniform(0.034, 0.055)
            u[:, 6] = rng.choice([-0.08, 0.08])
            b.append((c, u, 810))
    return b


def extend(b):
    # 拉长平台，保留变向、松杆、受力段位置。
    for j, (c, u, end) in enumerate(b):
        if end > 500:
            b[j] = (
                c,
                np.concatenate([u[:end], np.tile(u[end - 1], (600, 1)), u[end:]]),
                end + 600,
            )
    return b


def grade(arg):
    p, cfg, b = arg
    score = []
    steps = 0
    for c, u, end in b:
        y = run(p, c, u, cfg)[0]
        steps += len(y)
        if status(y, len(u)) != "time":
            score.append(120.0)
            continue
        if end < 0:
            score.append(
                2 * np.mean(abs(y[:, 18] - y[:, 1]))
                + 6 * max(0, abs(y[:, 3]).max() - 0.31)
                + 0.5 * np.mean(abs(y[:, 20] - y[:, 2]))
            )
            continue
        f = u[end - 1, 0]
        v = y[:, 18] * np.sign(f)
        f = abs(f)
        cost = 0.0
        if end > 500:
            tail = v[end - 330 : end]
            cost += (
                2.5 * abs(tail.mean() - f)
                + abs(v[245:390].mean() - f)
                + 1.5 * tail.std()
            ) / (0.024 + 0.12 * f)
            if end > 1100:
                cost += (4.0 * abs(tail.mean() - f) + tail.std()) / (0.013 + 0.035 * f)
                cost += 2 * abs(v[290:380].mean() - f) / (0.035 + 0.16 * f)
            cost += 0.55 * np.mean(abs(v[140:280] - f)) / (0.05 + 0.2 * f)
            cost += 7 * max(0, v[140:end].max() - 1.12 * f)
            cost += 1.5 * np.mean(abs(y[225:end, 20]))
        else:
            cost += 3 * abs(v[end - 36 : end].mean() - f) / (0.08 + f)
        x = (y[end:, 17] - y[end, 17]) * np.sign(u[end - 1, 0])
        cost += 0.72 * max(x) / (0.025 + 0.26 * abs(v[end])) + 18 * (
            max(x) - min(x[x.argmax() :])
        )
        cost += 0.52 * np.log1p(np.mean(abs(v[end + 190 :])) / 0.012) + 0.35 * np.log1p(
            np.mean(abs(y[end + 190 :, 20])) / 0.06
        )
        score.append(cost)
    return np.mean(score) + 0.12 * max(score), steps


def train(name, source, encoding, seed, loops):
    p, cfg = model(source)
    initial = cfg.dim == 22
    long = cfg.encoding == 8
    change_memory = cfg.encoding == 7 and encoding == 8
    cfg = replace(cfg, encoding=encoding)
    mix = encoding >= 5
    if mix and initial:
        cfg = replace(cfg, dim=26)
        w = np.zeros((130, 26), "f")
        w[:, :22] = p[:2860].reshape(130, 22)
        p = np.r_[w.ravel(), p[2860:]]
        p[[9, 11, 22, 23, 24, 25]] = [-0.25, -0.09, -0.19, -0.016, -0.085, 0.0]
    d = out / name
    d.mkdir(exist_ok=True)
    cfg.save(d)
    if initial:
        if encoding == 3:
            p[[9, 11]] = [-0.20, -0.39]
        if encoding == 4:
            p[[9, 11]] = [-0.48, -0.08]
    if encoding == 6 and initial:
        p[[9, 11, 22, 23, 24, 25]] = [-0.163, -0.036, -0.234, -0.035, -0.30, 0.215]
    if encoding >= 7 and initial:
        p[[9, 11, 22, 23, 24, 25]] = [-0.16, -0.025, -0.265, -0.025, -0.048, 0.115]
    if change_memory:
        p[[24, 25]] = [-0.156, 0.22]
    scale = np.zeros_like(p)
    w = scale[: 130 * cfg.dim].reshape(130, cfg.dim)
    w[:, [9, 11]] = 0.007
    w[0, [9, 11]] = 0.036
    w[1, [9, 11]] = 0.004
    if mix:
        w[:, [9, 11, 22, 23, 24, 25]] = 0.002
        w[0, [9, 11, 22, 23, 24, 25]] = [0.025, 0.024, 0.022, 0.014, 0.032, 0.014]
        if encoding == 6:
            w[0, [22, 23, 24, 25]] = [0.028, 0.012, 0.045, 0.045]
        if encoding >= 7:
            w[0, [9, 11, 22, 23, 24, 25]] = [0.017, 0.017, 0.020, 0.012, 0.026, 0.024]
        if not initial:
            w *= 0.46
    r = np.random.default_rng(seed)
    valid = [decks(731940, j, mix, encoding >= 7) for j in range(4)]
    if long:
        scale *= 0.6
        valid = list(map(extend, valid))
    best = np.inf
    steps = 0
    start = time.monotonic()
    with Pool(8) as pool:
        for j in range(loops + 1):
            if j % 4 == 0:
                score = np.mean(
                    [v[0] for v in pool.map(grade, [(p, cfg, b) for b in valid])]
                )
                np.save(d / f"g{j:03}.npy", p)
                if score < best:
                    np.save(d / "best.npy", p)
                    best = score
                print(
                    name,
                    j,
                    steps,
                    round(time.monotonic() - start, 1),
                    round(score, 5),
                    round(best, 5),
                    *p[[9, 11]],
                    flush=True,
                )
            if j == loops:
                break
            noise = r.standard_normal((8, p.size)).astype("f") * scale
            pop = np.vstack((p, p + noise, p - noise[:7]))
            b = decks(seed * 100, j, mix, encoding >= 7)
            if long:
                extend(b)
            a = pool.map(grade, [(q, cfg, b) for q in pop])
            steps += sum(t for _, t in a)
            costs = np.array([x for x, _ in a])
            elite = costs.argsort()[:3]
            elite = elite[costs[elite] < costs[0]]
            if len(elite):
                p += 0.8 * (pop[elite].mean(0) - p)
            scale *= 0.976 if mix else 0.967


if __name__ == "__main__":
    train(*sys.argv[1:3], *map(int, sys.argv[3:]))
