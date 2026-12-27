"""时间单位为控制拍，每拍 5 ms。七列为当前摇杆、探索噪声、外加双轮电流及纵向力。"""

import numpy as np

dt = 0.005


def sequence(r, k, level, n):
    u = np.zeros((n, 7), "f")
    start = round(min(0.65, n * dt * 0.14) / dt)
    t = np.arange(n) * dt
    end = n - min(300, n // 4)
    sign = r.choice([-1, 1], 2)
    vmax = [0.09, 0.27, 0.55, 0.90][level]
    wmax = [0.35, 1.2, 2.25, np.pi][level]
    v = (
        r.uniform(0.003, 0.02)
        if k % 8 == 1
        else r.uniform(0.02, 0.08)
        if k % 8 == 2
        else r.uniform(0.06, vmax)
    )
    w = r.uniform(0.18, wmax)
    if k % 16 == 15:
        v, w = vmax, wmax
    if k == 0:
        return u
    if k in (1, 2, 3, 4, 5, 15):
        u[start:end, :2] = [v if k != 3 else 0, w if k >= 3 else 0]
        if k == 4:
            u[: n // 2, 1] = 0
        if k == 5:
            u[: n // 2, 0] = 0
        if k == 2:
            u[start : n // 2, 0] = np.linspace(0, v, n // 2 - start)
        if k == 15:
            u[n // 2 : end, 0] *= -1
    elif k in (6, 7, 8):
        half = r.choice([30, 50, 90, 160])
        u[start:end, 0] = np.where(np.arange(end - start) // half % 2, -v, v)
        if k == 7:
            u[start:end, 1] = w * np.sin(t[start:end] * 5.3)
        if k == 8:
            u[:, 0] = 0
            u[start : start + r.integers(15, 75), 0] = v
    elif k in (9, 10):
        hz = r.uniform(0.2, 2.6)
        arg = t * hz if k == 9 else t * (0.2 + 1.8 * t / t[-1])
        u[start:end, 0] = v * np.sin(2 * np.pi * arg[start:end])
        u[start:end, 1] = w * (
            0.72 * np.sin(6.3 * t[start:end]) + 0.28 * np.sin(2.7 * t[start:end])
        )
    elif k in (11, 12):
        i = start
        while i < end:
            a = r.choice([-1.0, 0.0, 1.0], 2) * [v, w]
            j = min(end, i + r.integers(38, 296))
            u[i:j, :2] = np.linspace(u[i - 1, :2], a, j - i) if k == 12 else a
            i = j
    elif k in (13, 14):
        for i in range(start, end, 270):
            if k == 13:
                u[i : i + r.integers(5, 24), 6] = r.uniform(0.3, 1.55) * r.choice(
                    [-1, 1]
                )
            else:
                u[i : i + r.integers(6, 29), 4:6] = r.uniform(0.10, 0.45) * r.choice(
                    [-1, 0, 1], 2
                )
    if n >= 1600:
        u[n // 2 : n // 2 + 240, :2] = 0
        u[n // 2 + 240 : n // 2 + 420, :2] = [v, -w]
        u[n // 2 + 120 : n // 2 + 134, 6] = 0.6
        if n > 4000:
            u[2000:2380, :2] = 0
            u[2400:2600, :2] = [-0.08, 0.52]
    u[:, :2] *= sign
    edges = np.cumsum(r.integers(1, 5, size=n))
    idx = np.maximum.accumulate(np.where(np.isin(np.arange(n), edges), np.arange(n), 0))
    u[:, :2] = u[idx, :2]
    return u


def counts(a):
    v, w = a[:, 0], a[:, 1]
    return np.array(
        [
            len(a),
            np.sum((v == 0) & (w == 0)),
            np.sum((abs(v) > 0) & (abs(v) < 0.02)),
            np.sum((abs(v) >= 0.02) & (abs(v) < 0.08)),
            np.sum(abs(v) >= 0.45),
            np.sum(abs(w) >= 1.7),
            np.sum((v * w) != 0),
            np.sum(np.any(a[:, 4:] != 0, axis=1)),
        ]
        + [np.sum((i * v > 0) & (j * w > 0)) for i in [-1, 1] for j in [-1, 1]],
        dtype="i8",
    )


if __name__ == "__main__":
    for level in range(4):
        r = np.random.default_rng(13)
        a = np.vstack([sequence(r, k % 16, level, 800) for k in range(64)])
        x = counts(a)
        print(level, x, abs(a[:, :2]).max(0))
        assert min(x[1:4]) > 0 and min(x[6:]) > 0
    assert np.allclose(abs(a[:, :2]).max(0), [0.90, np.pi])
