"""反射 MLP 的整轨迹种群搜索。只读取环境回报，不加载控制器动作。"""

import argparse
import json
import time

from fields import PITCH, SPEED, YAW_RATE
from sim import calibrated, np, out, r15, run

cfg = calibrated()


def init(d, w, rng):
    theta = []
    sigma = []
    for a, b in [(d, w), (w, w), (w, 2)]:
        theta.extend(
            [
                rng.normal(size=(b, a)).ravel()
                * ((1.3 if b > 2 else 0.10) / np.sqrt(a)),
                np.zeros(b),
            ]
        )
        sigma.extend(
            [np.full(a * b, (0.37 if b > 2 else 0.95) / np.sqrt(a)), np.full(b, 0.01)]
        )
    return np.concatenate(theta).astype("f"), np.concatenate(sigma).astype("f")


def scenario(r, k, level, n):
    c = cfg.copy()
    c[0] = r.uniform(-0.055, 0.055)
    c[1] = r.uniform(-0.16, 0.16)
    c[10] = r.uniform(-3, 3)
    u = np.zeros((n, 2), "f")
    if level >= 1:
        c[2:5] = r.uniform([0.5, 0.86, 0.89], [1, 1.10, 1.06])
        c[5:10] = [
            r.uniform(0.15, 0.85),
            r.integers(2, 6),
            r.normal(0, 0.008),
            r.uniform(0.15, 0.65),
            r.uniform(0.035, 0.09),
        ]
        sign = r.choice([-1, 1])
        if k == 1:
            c[0] = sign * r.uniform(0.11, 0.26)
        if k >= 2:
            if k != 3:
                u[n // 6 : 3 * n // 4, 0] = sign * r.uniform(0.075, 0.23)
            if k != 2:
                u[n // 5 : 2 * n // 3, 1] = r.uniform(0.45, 1.25) * r.choice([-1, 1])
            if k == 4:
                u[n // 2 :] *= -1
    if level >= 2:
        if k in [5, 6]:
            c[0] = [1.071, -0.961][k - 5]
            c[1] = 0
            u[:] = 0
            if level >= 3:
                u[int(n * 0.65) : int(n * 0.85), 0] = r.choice([-1, 1]) * 0.13
        if k == 1:
            c[0] = r.choice([-1, 1]) * r.uniform(0.23, 0.55)
            c[12] = r.uniform(-1, 1)
        if k == 4:
            u[:, 0] = np.sign(np.sin(np.arange(n) * 0.005 * r.uniform(3, 9))) * 0.14
    return c, u


def reward(t, n):
    v = t[:, SPEED]
    y = t[:, YAW_RATE]
    p = t[:, PITCH]
    i = t[:, 13:15]
    cmd = t[:, 1]
    turn = t[:, 2]
    err = np.cumsum(cmd) * 0.005 - t[:, 17]
    dy = np.cumsum(turn - y) * 0.005
    change = np.diff(t[:, 11:13], axis=0, prepend=np.zeros((1, 2)))
    cost = (
        2.1 * np.tanh(((v - cmd) / 0.16) ** 2)
        + 1.35 * np.tanh(((y - turn) / 0.85) ** 2)
        + 1.9 * np.tanh((p / 0.19) ** 2)
        + 0.85 * np.tanh((err / 0.10) ** 2)
        + 0.55 * np.tanh((dy / 0.28) ** 2)
        + 0.04 * np.sum(i * i, axis=1)
        + 0.18 * np.sum(change * change, axis=1)
        + 0.3 * np.tanh(((v - t[:, 8]) / 0.13) ** 2)
    )
    return float(
        (7.2 - cost).sum() / n - 2.5 * (1 - len(t) / n) - 1.3 * (abs(p[-1]) > 0.5)
    )


def score(p, d, w, f, cases):
    scores = []
    steps = 0
    for c, u in cases:
        t = run(c, u, p, d, w, f)
        scores.append(reward(t, len(u)))
        steps += len(t)
    return np.mean(scores) + 0.24 * min(scores), steps


def train(
    name,
    seed,
    d=19,
    w=24,
    flags=1,
    gen=18,
    pop=20,
    parent="",
    level=0,
    scale=1.0,
    n=300,
):
    folder = out / name
    folder.mkdir(exist_ok=True)
    rng = np.random.default_rng(seed)
    cases_rng = np.random.default_rng(seed + 997)
    center, sigma = init(d, w, rng)
    if parent:
        center = r15() if parent == "r15" else np.load(out / parent / "best.npy")
    if parent:
        sigma *= 0.23
    sigma *= scale
    best = -1e5
    steps = 0
    start = time.monotonic()
    cfg = {
        "name": name,
        "d": d,
        "w": w,
        "flags": flags,
        "gen": gen,
        "seed": seed,
        "pop": pop,
        "n": n,
        "parent": parent,
        "scale": scale,
        "level": level,
    }
    (folder / "params.json").write_text(json.dumps(cfg))
    val_rng = np.random.default_rng(76518)
    val = [scenario(val_rng, i, 3, 540) for i in range(7)]

    # 独立固定验证集，课程切换不丢弃较好的旧中心。
    def evaluate(x):
        nonlocal best
        v, _ = score(x, d, w, flags, val)
        if v > best:
            best = v
            np.save(folder / "best.npy", x)
        return v

    evaluate(center)
    for g in range(gen):
        stage = max(
            level,
            0
            if g < gen * 0.26
            else 1
            if g < gen * 0.61
            else 2
            if g < gen * 0.85
            else 3,
        )
        cases = [
            scenario(cases_rng, k, stage, n)
            for k in (
                [0, 1]
                if stage == 0
                else [0, 2, 3, 4]
                if stage == 1
                else [0, 1, 2, 3, 4, 5, 6]
            )
        ]
        eps = rng.standard_normal((pop // 2, len(center)), dtype="f")
        batch = center + np.concatenate([eps, -eps]) * sigma
        batch[0] = center
        scores = []
        for theta in batch:
            z, l = score(theta, d, w, flags, cases)
            scores.append(z)
            steps += l
        rank = np.argsort(scores)[::-1][: max(4, pop // 6)]
        weights = np.exp(-np.arange(len(rank)) / (0.45 * len(rank)))
        weights /= weights.sum()
        elite = batch[rank]
        mean = weights @ elite
        center += 0.61 * (mean - center)
        sigma += 0.24 * (
            np.maximum(0.002, (weights @ (elite - mean) ** 2) ** 0.5) - sigma
        )
        v = evaluate(center)
        evaluate(elite[0])
        if parent and g % 4 == 3 and v < best - 0.45:
            center = np.load(folder / "best.npy")
        np.savez(
            folder / "latest.npz",
            center=center,
            sigma=sigma,
            g=g,
            steps=steps,
            best=best,
        )
        print(
            name,
            g,
            stage,
            steps,
            round(max(scores), 3),
            round(v, 3),
            round(best, 3),
            round(time.monotonic() - start, 1),
            flush=True,
        )


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("name")
    for k, v in {
        "seed": 17,
        "d": 19,
        "w": 24,
        "flags": 1,
        "gen": 18,
        "pop": 20,
        "parent": "",
        "level": 0,
        "scale": 1.0,
        "n": 300,
    }.items():
        a.add_argument("--" + k, type=type(v), default=v)
    train(**vars(a.parse_args()))
