"""实车和评估用同一回中协议，负载在世界坐标；转弯时同时报告世界位置与有向弧长。"""

import sys
from dataclasses import replace
from multiprocessing import Pool

import numpy as np
from joystick import gesture
from objects import domain, floor_family

from engine import model, out, run, status
from metrics import braking, first, rms, write


def paths(j, seed, full):
    s = (-1) ** j
    r = np.random.default_rng(seed + j)
    c = np.r_[
        floor_family(domain(r, 1, full and j % 4 == 3), r), r.uniform(-0.00075, 0.00075)
    ].astype("f")
    c[6] = r.choice([4, 5, 5, 6])
    c[11] = r.uniform(7.9, 8.22)
    for label in [
        "free",
        "positive",
        "negative",
        "unload",
        "rope",
        "tap",
        "arc",
        "spin",
        "resume",
        "switch",
        "crawl",
        "reverse",
        "start+",
        "start-",
    ] + (
        [
            "heavy",
            "slack",
            "sweep",
            "curve",
            "slow",
            "pulse",
            "micro",
            "regrip",
            "roll",
            "slalom",
            "cross",
            "turn_release",
            "v_release",
            "straight",
            "corner",
        ]
        if full
        else []
    ):
        q = c.copy()
        u = np.zeros((1720 if full else 1120, 17), "f")
        d = 0.15 * s
        end = 340
        u[120:end, 0] = d
        u[:, 12] = 0.045
        if label in ("positive", "negative", "unload", "heavy", "regrip"):
            sign = (
                1
                if label in ("positive", "unload")
                else -1
                if label == "negative"
                else -s
            )
            u[end + 50 :, 6] = sign * (
                0.08 if label in ("positive", "negative") else 0.12
            )
            if label == "unload":
                u[1000:, 6] = 0
            if label == "regrip":
                u[740:1110, 6] = 0
            if label == "heavy":
                u[:, 12:14] = [0.078, 0.028]
        if label in ("rope", "slack", "arc"):
            phi = 0.42 if j % 4 < 2 else -2.97
            u[:, 7:15] = [
                np.cos(phi),
                np.sin(phi),
                0.09 if label == "slack" else -0.018,
                1.12,
                0.056,
                0.055,
                -0.027,
                0.096,
            ]
            if label == "arc":
                u[135:end, 1] = s * 0.81
        if label == "tap":
            u[:, :2] = 0
            u[120:225, 0] = s * 0.11
            end = 225
        if label == "slow":
            u[245:end, 0] = np.linspace(d, 0, 96)[:-1]
        if label == "spin":
            u[:, 0] = 0
            u[120:end, 1] = s * 1.4
        if label == "pulse":
            u[:, :2] = 0
            u[310:end, 6] = s * 0.85
        if label in ("resume", "reverse"):
            i = 340 if label == "reverse" else 408
            end = i + 192
            u[i:end, 0] = -d
        if label in ("crawl", "micro"):
            u[120:end, 0] = s * (0.04 if label == "crawl" else 0.012)
        if label in ("straight", "corner", "turn_release", "v_release"):
            end = 535
            u[120:end, 0] = s * 0.6
            if label != "straight":
                u[120:end, 1] = (-1) ** (j // 2) * 2.094395
            if label == "turn_release":
                u[370:end, 1] = 0
            if label == "v_release":
                u[370:end, 0] = 0
        if label.startswith("start"):
            u[:] = 0
            q[0] = 1.071 if label == "start+" else -0.961
            q[2] = r.uniform(0.54, 0.79)
            u = u[:750]
            end = 250
        if label in ("switch", "sweep", "curve", "roll", "slalom", "cross"):
            n = 2650 if label == "switch" else len(u)
            u = np.zeros((n, 17), "f")
            u[:, :7] = gesture(
                r,
                "cross" if label == "switch" else "trim" if label == "sweep" else label,
                n,
            )
            if label == "switch":
                q[18] = 1
                u[1440:1750, :2] = [0.19 * s, 0.78]
                u[1860:2080, :2] = [-0.17 * s, -0.5]
            end = np.flatnonzero(np.any(u[:, :2] != 0, axis=1))[-1] + 1
        yield label, q, u, end


def eval_one(arg):
    tag, j, seed, full = arg
    name, *opt = tag.split("@")
    p, cfg = model(name)
    for item in opt:
        cfg = replace(
            cfg,
            **{
                "clear": dict(clear=1),
                "nodirect": dict(direct=0),
                "free": dict(mirror=0),
                "mask": dict(reference=0),
            }[item],
        )
    rows = []
    for label, c, u, end in paths(j, seed, full):
        y, x, h = run(p, c, u, cfg)
        state = status(y, len(u))
        f = y[:, 1]
        w = y[:, 2]
        v = y[:, 18]
        z = y[:, 20]
        moving = (f != 0) | (w != 0)
        gain = lambda a, b: a @ b / (a @ a) if a @ a > 0.001 else np.nan
        err = lambda a, b: rms(a[moving] - b[moving]) if moving.any() else np.nan
        row = dict(
            model=tag,
            j=j,
            case=label,
            status=state,
            seconds=0.005 * len(y),
            direction=(-1) ** j,
            rate=max(abs(y[:, 4])),
            span=np.ptp(y[:, 17]),
            vgain=gain(f, v),
            wgain=gain(w, z),
            verr=err(f, v),
            werr=err(w, z),
            vmax=max(abs(v)),
            sat=np.mean(abs(y[:, 11:13]) > 3.96),
            first_anchor=first(y[end:, 30] >= 10),
            first_yaw=first(y[end:, 31] >= 10),
            force=max(abs(y[:, 40])),
            tension=max(y[:, 44]),
        )
        if state == "time" and label not in ("start+", "start-"):
            direction = np.sign(v[end]) or 1
            durations = [320, 600, 1200] if full else [320, 600]
            for n in durations:
                if end + n > len(y):
                    continue
                a = y[end : end + n]
                b = braking(
                    a[:, 17],
                    a[:, 18],
                    a[:, 20],
                    a[:, 4],
                    a[:, 11:13].mean(1),
                    a[:, 13:15].mean(1),
                    direction,
                )
                row.update({f"{k}_{n}": val for k, val in b.items()})
            row.update(
                dx=y[-1, 37] - y[end, 37],
                dy=y[-1, 38] - y[end, 38],
                peak_motion=np.ptp(y[: end + 100, 17]),
                turn_motion=np.ptp(np.unwrap(y[: end + 100, 27])),
                dreq=(y[end, 11:13] - y[end - 1, 11:13]).mean(),
                reach=max(abs(v[:end])) >= 0.9 * max(abs(f)) if np.any(f) else np.nan,
            )
            if label in ("unload", "regrip"):
                t = 1000 if label == "unload" else 740
                row.update(
                    secondary=max(abs(y[t : t + 360, 17] - y[t, 17])),
                    before_unload=y[t, 18],
                )
            if label in ("turn_release", "v_release"):
                row.update(
                    remaining_error=rms(
                        (v - f if label == "turn_release" else z - w)[370:535]
                    )
                )
            if label in ("free", "reverse", "resume", "crawl", "slow", "micro"):
                row.update(
                    t50=first(v[120:340] * np.sign(f[120]) >= 0.5 * abs(f[120])),
                    ripple=np.std(v[260:330]),
                    stop_ratio=np.mean(
                        np.diff(y[220:330:20, 17]) * np.sign(f[120]) < 0.0001
                    ),
                )
            if label == "reverse":
                row.update(t_reverse=first(v[340:end] * np.sign(f[340]) > 0.075))
            if label == "slow":
                row.update(during_release=abs(y[end, 17] - y[245, 17]))
        rows.append(row)
    return rows


def summary(rows):
    for name in dict.fromkeys(x["model"] for x in rows):
        r = [x for x in rows if x["model"] == name]
        a = [
            x
            for x in r
            if x["case"] in ("positive", "negative", "rope", "free", "unload")
            and "back_600" in x
        ]
        b = [x for x in r if x["case"] == "free" and "back_600" in x]

        def med(k, s):
            return round(float(np.nanmedian([x[k] for x in s])), 4) if s else "-"

        print(
            name,
            sum(x["status"] == "time" for x in r),
            len(r),
            "b",
            *[med(k, b) for k in ("vgain", "v0_600", "brake_600", "back_600")],
            "all",
            sum(np.isfinite(x["strict_600"]) for x in a),
            len(a),
            *[med(k, a) for k in ("back_600", "travel_600", "tail_600")],
            flush=True,
        )


if __name__ == "__main__":
    name, seed, n, full, *tags = sys.argv[1:]
    with Pool(10) as pool:
        rows = [
            x
            for block in pool.map(
                eval_one,
                [(m, j, int(seed), int(full)) for m in tags for j in range(int(n))],
            )
            for x in block
        ]
    write(out / (name + ".csv"), rows)
    summary(rows)
