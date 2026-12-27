"""滚动选模和独立留出。每个样本记录同拍误差、运动完成度、松杆后的实际轨迹。"""

import csv
import sys
from multiprocessing import Pool

import numpy as np

from joystick import gesture, styles
from objects import domain, floor_family
from pad_brake import exercise
from world import alive, out, run


def trials(j, seed, large):
    r = np.random.default_rng(seed + j)
    for key in (
        "pos",
        "neg",
        "small",
        "medium",
        "large",
        "full",
        "flick",
        "half",
        "both",
        "spin",
        *(styles if large else ("reverse", "double", "roll", "curve", "square")),
    ):
        c = floor_family(domain(r, 1, large and j % 3 == 2), r)
        u = np.zeros((758, 7), "f")
        sign = (-1) ** j
        if key in ("pos", "neg"):
            c[0] = 1.071 if key == "pos" else -0.961
            c[2] = r.uniform(0.6, 0.78)
        elif key in ("small", "medium", "large"):
            f = {"small": 0.065, "medium": 0.135, "large": 0.24}[key]
            u[130:260, 0] = sign * f
        elif key in ("full", "flick", "half", "both", "spin"):
            u = exercise(j + seed * 2, key, 2 / 3)
        else:
            u = gesture(r, key, 1088)
        yield key, c, u


def metrics(y):
    v = y[:, 18]
    w = y[:, 20]
    x = y[:, 17]
    f, z = y[:, 1:3].T
    m = (f != 0) | (z != 0)
    start, end = (np.flatnonzero(m)[[0, -1]] + [0, 1]) if m.any() else (0, 300)
    tail = slice(end, None)
    k = np.flatnonzero(
        np.convolve(
            ((abs(v[tail]) < 0.03) & (abs(w[tail]) < 0.1)).astype(int),
            np.ones(60),
            "valid",
        )
        == 60
    )
    gain = lambda a, b: a @ b / (a @ a) if a @ a > 1e-5 else np.nan
    err = lambda a, b: np.sqrt(np.mean((a[m] - b[m]) ** 2)) if m.any() else np.nan

    def first(t):
        return np.argmax(t) * 0.005 if t.any() else np.nan

    ref = f[start:end]
    sgn = np.sign(ref[np.argmax(abs(ref))])
    use = v[start:end] * sgn
    return dict(
        v0=abs(v[end]),
        w0=abs(w[end]),
        brake=max(abs(x[tail] - x[end])),
        travel=np.sum(abs(v[tail])) * 0.005,
        rebound=np.sum(abs(v[tail])) * 0.005 - abs(x[-1] - x[end]),
        stop=k[0] * 0.005 if len(k) else np.nan,
        v_gain=gain(f, v),
        w_gain=gain(z, w),
        v_err=err(f, v),
        w_err=err(z, w),
        half=first(use > 0.5 * max(abs(ref))),
        peak=max(abs(v[tail])),
        tail=np.std(v[-90:]),
        span=np.ptp(x),
        rate=np.std(y[-90:, 4]),
        iq=np.sqrt(np.mean(y[:, 13:15] ** 2)),
        iw=max(abs(y[:, 11:13]).ravel()),
    )


def evaluate(arg):
    model, j, seed, large = arg
    p = np.load(out / model)
    rows = []
    for i, (key, c, u) in enumerate(trials(j, seed, large)):
        y = run(
            p,
            c,
            u,
            mode=(
                6 if model.startswith("park") else 5 if model.startswith("stop") else 4
            ),
        )[0]
        rows.append(
            dict(
                model=model,
                trial=j,
                case=key,
                index=i,
                ok=int(alive(y, len(u))),
                seconds=len(y) * 0.005,
                **metrics(y),
            )
            if alive(y, len(u))
            else dict(
                model=model, trial=j, case=key, index=i, ok=0, seconds=len(y) * 0.005
            )
        )
    return rows


if __name__ == "__main__":
    name, seed, n, *models = sys.argv[1:]
    with Pool(8) as pool:
        rows = [
            x
            for group in pool.map(
                evaluate,
                [(m, j, int(seed), int(n) >= 8) for m in models for j in range(int(n))],
            )
            for x in group
        ]
    with open(out / (name + ".csv"), "w") as f:
        w = csv.DictWriter(f, fieldnames=max(rows, key=len).keys(), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    print(
        "network fail riseFail fullBrake fullV0 shortBrake shortV0 stepGain shortGain rebound vErr wErr tails"
    )
    for m in models:
        t = [r for r in rows if r["model"] == m]

        def avg(k, keys=None):
            b = [
                r[k]
                for r in t
                if r["ok"] and (keys is None or r["case"] in keys) and np.isfinite(r[k])
            ]
            return round(float(np.mean(b)), 4) if b else "-"

        q = [r for r in t if not r["ok"]]
        print(
            m,
            len(q),
            sum(x["case"] in ("pos", "neg") for x in q),
            *(
                avg(k, keys)
                for k, keys in [
                    ("brake", ["full"]),
                    ("v0", ["full"]),
                    ("brake", ["medium", "large"]),
                    ("v0", ["medium", "large"]),
                    ("v_gain", ["medium", "large"]),
                    ("v_gain", ["small"]),
                    ("rebound", ["full", "large", "half"]),
                    ("v_err", styles),
                    ("w_err", styles),
                    ("tail", None),
                ]
            ),
        )
