"""保留集。过去见过的 102 条仅作回归。真实纵向路径和轮程分别计分。"""

import csv
import sys

import numpy as np

from evaluate import actor, cases, metrics, scenario
from fields import PATH, PITCH, SPEED, YAW_RATE
from sim import motion, out, run

extra = ["m", "n", "mix", "switch", "slope", "random", "short", "stepneg", "lowneg"] + [
    f"sine{amp}_{hz}" for amp in (6, 15) for hz in (0.25, 0.5, 1, 2, 3)
]
root_seed = 9557000


def switch(t):
    rng = np.random.default_rng(641383)
    edges = np.cumsum(rng.uniform(0.29, 1.28, 384))
    impulses = rng.choice(
        [-1.0, -0.65, 0.0, 0.65, 1.0], (384, 2), p=[0.20, 0.18, 0.24, 0.18, 0.20]
    )
    return (
        impulses[np.searchsorted(edges, t - 0.55)]
        * [0.42, 1.7]
        * ((t > 0.55) & (t < 70))[:, None]
    ).astype("f")


def trial(case, seed, j):
    c, u = scenario(case if case in cases else "still", seed)
    r = np.random.default_rng(seed + 987)
    c = np.pad(c, (0, 11))
    c[15:17] = [r.uniform(0.101, 0.125), r.uniform(3, 11)]
    c[19:23] = [
        r.uniform(0, 0.0007),
        1,
        r.uniform(-0.024, 0.016),
        r.uniform(-0.08, 0.08),
    ]
    c[24] = seed
    if case.startswith(("support", "ride")):
        c[0] += r.uniform(-0.018, 0.018)
        c[1] = r.uniform(-0.065, 0.065)
        c[23] = r.uniform(-0.016, 0.016)
    if case == "switch":
        u = switch(np.arange(14400) * 0.005)
        c[18] = 1
    if case in ("m", "n", "short"):
        u = motion() * (1 if case == "m" else -1)
        if case == "short":
            u[:] = 0
            u[160:1060, 0] = np.repeat([0.048, -0.048] * 15, 30)
    if case in ["stepneg", "lowneg"]:
        u[160:600, 0] = -0.20 if case == "stepneg" else -0.056
    if case == "slope":
        c[17] = (-1) ** j * 0.035
        u[200:700, 0] = 0.1
    if case in ("mix", "random"):
        i = 130
        while i < 1000:
            n = r.integers(28, 80) if case == "random" else r.integers(75, 240)
            u[i : i + n] = [
                r.choice([-0.11, 0.11, -0.18, 0.18]),
                0 if case == "random" else r.uniform(-0.82, 0.82),
            ]
            i += n
    if case.startswith("sine"):
        amp, hz = map(float, case[4:].split("_"))
        u = np.zeros((2800, 2), "f")
        u[200:2600, 0] = 0.01 * amp * np.sin(np.arange(2400) * 0.005 * 2 * np.pi * hz)
    return c, u


def window(x, n):
    a = (
        np.flatnonzero(
            np.convolve(np.asarray(x, dtype=float), np.ones(n), "valid") == n
        )
        if len(x) >= n
        else []
    )
    return a[0] * 0.005 if len(a) else np.nan


def stop(x, v, yaw):
    # 联合运动片段必须有至少 400 ms 的零纵向指令。
    start = v[0]
    dx = x - x[0]
    d = np.diff(dx)
    t = window(abs(v) < 0.025, 30)
    return [
        start,
        abs(dx).max(),
        np.sum(abs(d)),
        dx[-1],
        np.maximum(0, -np.sign(start) * d).sum(),
        t,
        int(np.isnan(t)),
        np.ptp(x[-30:]),
        yaw[-1] - yaw[0],
    ]


stop_columns = [
    "v0",
    "maximum",
    "cumulative",
    "net",
    "back",
    "settled",
    "miss",
    "drift",
    "heading",
]


def stops(u, x, v, h):
    for i in np.flatnonzero((abs(u[:-1]) > 0.04) & (u[1:] == 0)) + 1:
        end = i
        while end < min(i + 200, len(u)) and u[end] == 0:
            end += 1
        if end - i >= 80:
            yield [i, *(stop(x[i:end], v[i:end], h[i:end]))]


def diagnostics(y, case):
    u = y[:, 1]
    v = y[:, SPEED]
    w = y[:, YAW_RATE]
    h = y[:, PITCH]
    x = y[:, PATH]
    ex = x - np.cumsum(u) * 0.005
    ey = np.cumsum(w - y[:, 2]) * 0.005
    f = lambda z: np.flatnonzero(z)[0] * 0.005 if z.any() else np.nan
    rise = case.startswith(("support", "ride"))
    sign = np.sign(h[0])
    r = {
        "path_iae": abs(ex).sum() * 0.005,
        "yaw_iae": abs(ey).sum() * 0.005,
        "xmax": abs(ex).max(),
        "ymax": abs(ey).max(),
        "xe": ex[-1],
        "ye": ey[-1],
        "capture": f(y[:, 22] > 0) if rise else np.nan,
        "cross": f(h * sign < 0) if rise else np.nan,
        "overshoot": max(0, (-h * sign).max()) if rise else np.nan,
        "span": np.ptp(x),
        "odo_span": np.ptp(y[:, 7]),
        "stable": window(
            (abs(h) < 0.06) & (abs(v) < 0.035) & (abs(y[:, 4]) < 0.25), 60
        ),
        "request_peak": abs(y[:, 11:13]).max(),
        "target_peak": abs(y[:, 24:26]).max(),
        "target_sat": np.mean(abs(y[:, 24:26]) >= 5.999),
        "abort": int(y[-1, 28]),
        "exit": int(y[-1, 29]),
        "phase": np.nan,
        "mag": np.nan,
    }
    if case.startswith("sine") and len(y) >= 2600:
        hz = float(case.split("_")[1])
        s = slice(200, 2600)
        wave = np.exp(-2j * np.pi * hz * y[s, 0])
        g = (v[s] @ wave) / (u[s] @ wave)
        r.update(phase=np.angle(g, deg=True), mag=abs(g))
    return r


def assess(name):
    model = actor(name)
    rows = []
    brakes = []
    for i, k in enumerate(cases + extra):
        for j in range(6):
            seed = root_seed + i * 100 + j
            c, u = trial(k, seed, j)
            y = run(c, u, *model)
            m = metrics(y, k, len(u))
            rows.append(dict(model=name, case=k, seed=seed, **m, **diagnostics(y, k)))
            for b in stops(y[:, 1], y[:, PATH], y[:, SPEED], np.unwrap(y[:, 27])):
                brakes.append([name, k, seed, *b])
            if j == 0 or not m["alive"]:
                np.savez_compressed(out / f"hold_{name}_{k}_{j}.npz", c=c, u=u, data=y)
    with open(out / f"hold_{name}.csv", "w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    with open(out / f"stop_{name}.csv", "w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["model", "case", "seed", "frame", *stop_columns])
        w.writerows(brakes)
    print(
        name,
        len(rows),
        sum(r["passed"] for r in rows[:102]),
        sum(r["alive"] for r in rows),
        flush=True,
    )


if __name__ == "__main__":
    for name in sys.argv[1:]:
        assess(name)
