"""随机初始网络按环境回报筛选。仅使用本轮独立种子。"""

import sys
import time

import numpy as np

from world import alive, nominal, out, run


def init(r, h, w):
    return np.concatenate(
        [
            r.normal(0, 0.025, 32),
            r.normal(0, 0.16, w * 16),
            r.uniform(-0.17, 0.17, 3 * h * (16 + h + 2))
            if h
            else r.normal(0, 0.1, w * w),
            r.normal(0, 0.018, 2 * (w + (h or w))),
        ]
    ).astype("f")


def windows(r, g):
    scenes = []
    for k in range(5 if g >= 6 else 3):
        c = nominal()
        c[0] = r.uniform(-0.045, 0.045)
        c[1] = r.uniform(-0.18, 0.18)
        n = 170 if g < 5 else 320
        a = np.zeros((n, 7), "f")
        if k == 0:
            c[0] = r.choice([-1.0, 1.0]) * (0.06 if g < 6 else r.uniform(0.08, 0.26))
        if g >= 2:
            if k == 1:
                a[12 : n * 2 // 3, 0] = r.choice([-1.0, 1.0]) * 0.13
            if k == 2:
                a[12 : n * 2 // 3, 1] = r.choice([-1.0, 1.0]) * 0.75
        if k == 3:
            c[0] = r.choice([-1.0, 1.0]) * (
                r.uniform(0.25, 0.6) if g < 10 else r.choice([1.071, 0.961])
            )
            c[1] = 0
        if k == 4:
            if g >= 10:
                c[0] = 1.071 if scenes[3][0][0] < 0 else -0.961
                c[1] = 0
            else:
                a[40:235, :2] = 0.16, -0.65
        scenes.append((c, a))
    return scenes


def score(t, n):
    if not alive(t, n):
        return -7 + 4 * len(t) / n
    u = t[:, 1]
    v = t[:, 18]
    w = t[:, 2]
    z = t[:, 20]
    loss = (
        abs(v - u) / 0.16
        + abs(w - z) / 0.85
        + 0.08 * abs(t[:, 4])
        + 0.08 * (t[:, 13] ** 2 + t[:, 14] ** 2)
    ).mean()
    for f, y in [(u, v), (w, z)]:
        if f @ f > 0.001:
            loss += min(2, abs(1 - f @ y / (f @ f)))
    if abs(t[0, 3]) > 0.8:
        loss += 2 * abs(v[-30:]).mean()
    return 4 - loss


def search(name, seed, h, w):
    r = np.random.default_rng(seed)
    p = init(r, h, w)
    dest = out / name
    dest.mkdir(exist_ok=True)
    np.save(dest / "random.npy", p)
    # 随机探索直连层的纵向与差模通道，之后 PPO 训练所有层。
    ids = np.array([0, 1, 2, 3, 4, 11, 21, 22, 23, 24, 28])
    mu = np.zeros(len(ids))
    sd = np.array([0.9, 0.65, 0.85, 0.8, 0.45, 0.55, 0.55, 0.55, 0.45, 0.18, 0.4])
    start = time.monotonic()
    steps = 0
    best = -1e9
    for g in range(19):
        batch = r.normal(mu, sd, (26, len(ids)))
        if g:
            batch[0] = mu
        cases = windows(r, g)
        scores = []
        for par in batch:
            p[ids] = par
            vals = []
            for c, u in cases:
                t = run(p, c, u, h, w)[0]
                steps += len(t)
                vals.append(score(t, len(u)))
            scores.append(np.mean(vals) + 0.3 * min(vals))
        elite = batch[np.argsort(scores)[-5:]]
        mu = elite.mean(0)
        sd = 0.35 * sd + 0.65 * np.maximum(0.025, elite.std(0))
        p[ids] = elite[-1]
        if g >= 10 and max(scores) > best:
            best = max(scores)
            np.save(dest / "warm.npy", p)
        print(
            name,
            g,
            steps,
            round(max(scores), 3),
            round(time.monotonic() - start, 2),
            flush=True,
        )


if __name__ == "__main__":
    search(sys.argv[1], *map(int, sys.argv[2:]))
