"""独立评价。所有旧策略仅由本模块读取。"""

import csv
import sys
from pathlib import Path

import numpy as np
from suite import switch

from assess import model
from commands import sequence
from objects import floor_family
from return_test import fields, recovery
from road import events, stimulus
from world import domain, out, run

root = Path(__file__).resolve().parent


def params(name):
    if name in ["lqi", "555", "fit2", "fp2"]:
        path = root.parent / "rl200"
        if name == "lqi":
            return [np.zeros(1, "f"), 0, 0, False, 0, False, 1]
        p = path / "policy555.npy" if name == "555" else path / "full" / (name + ".npy")
        return [np.load(p), 0, 0, False, 0, False, 2]
    clear = name in ("reset", "holdreset")
    n = "s3final" if name == "reset" else "holdfinal" if clear else name
    f = root / (
        {
            "s3nom_g032.npy": "s3nom",
            "s3pol_g032.npy": "s3paired",
            "free_g024.npy": "free24",
            "revise_g024.npy": "revise24",
        }.get(n, n)
        + ".npy"
    )
    if not f.exists():
        f = out / n
    return [np.load(f), *model(n), clear, 0]


def test(name, c, a):
    return run(*[params(name)[0], c, a, *params(name)[1:]])[0]


def rms(x):
    return (np.mean(x**2)) ** 0.5


def classify(y, n):
    if y[-1, 23] or not np.isfinite(y).all():
        return "numerical"
    if y[-1, 28]:
        return "no_lift"
    if y[-1, 29]:
        return "exit"
    if y[-1, 39] == 2:
        return "contact"
    if len(y) < n or y[-1, 39]:
        return "fall"
    return "time"


def wr(path, rows):
    with open(path, "w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def distribution(seed, foreign):
    r = np.random.default_rng(seed)
    c = floor_family(domain(r, 2 if foreign else 1, foreign), r)
    if foreign:
        c[8] = r.uniform(0.55, 1.1)
        c[9] *= r.uniform(0.88, 1.22)
        c[35] = r.uniform(0.0003, 0.0019)
    return c


def scenario_set(j):
    sign = (-1) ** j
    r = np.random.default_rng(402981 + j)
    for k in [
        "quiet",
        "push",
        "bias",
        "taps",
        "single",
        "common",
        "diff",
        "switch",
        "long",
        "churn",
        "start_p",
        "start_n",
        "shock",
        "step",
        "reverse",
        "short",
        "steer",
        "fast",
        "release",
        "hand",
        "sweep",
        "adapt",
    ]:
        u = np.zeros((1300, 7), "f")
        if k == "quiet":
            u = np.zeros((6000, 7), "f")
        if k in ("push", "bias", "taps"):
            if k == "push":
                u[200:220, 6] = sign * r.uniform(0.6, 1.6)
            if k == "bias":
                u[200:575, 6] = sign * r.uniform(0.07, 0.26)
            if k == "taps":
                for i in range(200, 690, 110):
                    u[i : i + 15, 6] = r.uniform(0.45, 1.2) * r.choice([-1, 1])
        if k in ("common", "diff", "single"):
            u[200:220, 4:6] = (
                sign * 0.32 * np.array([1, {"common": 1, "diff": -1, "single": 0}[k]])
            )
        if k == "switch":
            u = np.zeros((14400, 7), "f")
            u[:, :2] = switch(np.arange(14400) * 0.005)
        if k == "long":
            from evaluate import scenario

            u = np.zeros((14400, 7), "f")
            u[:, :2] = scenario("long", 573240 + j)[1]
        if k == "churn":
            u = sequence(r, 11, 3, 6000)
        if k == "shock":
            u[140:850, 0] = sign * 0.17
            u[520:535, 6] = 1.45 * sign
        if k in ("step", "fast", "steer", "release"):
            u[200:610, 0] = sign * dict(step=0.24, fast=0.9, steer=0, release=0.7)[k]
            if k == "steer":
                u[200:610, 1] = sign * np.pi
            if k == "fast":
                u[610:922, 0] = -sign * 0.9
        if k in ("short", "reverse"):
            half = 30 if k == "short" else 50
            u[160 : 160 + 16 * half, 0] = (
                np.repeat(
                    [0.048 if k == "short" else 0.15, -0.048 if k == "short" else -0.15]
                    * 8,
                    half,
                )
                * sign
            )
        if k == "hand":
            u = sequence(r, 12, 3, 3400)
        if k == "sweep":
            u = sequence(r, 9, 3, 3450)
        if k == "adapt":
            u = np.zeros((6200, 7), "f")
            for i in [140, 1680, 4550]:
                u[i : i + 280, :2] = [sign * 0.15, 0.55]
                u[i + 365 : i + 620, :2] = [-sign * 0.15, -0.55]
        yield k, u
    for speed in [
        0.003,
        0.005,
        0.01,
        0.015,
        0.02,
        0.028,
        0.04,
        0.052,
        0.065,
        0.08,
        0.13,
        0.24,
        0.45,
        0.70,
        0.90,
    ]:
        u = np.zeros((1400, 7), "f")
        u[140:960, 0] = sign * speed
        yield f"crawl{speed}", u
    for i, (speed, r) in enumerate(
        [(0.065, 0.32), (0.24, 1.2), (0.45, 1.7), (0.70, 2.4), (0.9, 3.14)]
    ):
        for chan in ["v", "w", "both"]:
            u = np.zeros((1330, 7), "f")
            if chan != "w":
                u[140:875, 0] = sign * speed
            if chan != "v":
                u[140:875, 1] = (-1) ** (j // 2) * r
            yield f"axis{i}_{chan}", u
    for axis in [0, 1]:
        for hz in [0.25, 0.5, 1, 2, 3]:
            u = np.zeros((2100, 7), "f")
            u[160:1760, axis] = (
                sign
                * (0.14 if not axis else 0.6)
                * np.sin(hz * np.arange(1600) * np.pi / 100)
            )
            yield f"sine{axis}_{hz}", u
    for key in ["w", "k", "p", "i", "o", "d"]:
        yield key, stimulus(key if j % 2 == 0 or key == "o" else key.upper())


def protocol(name, ntrials=6):
    args = params(name)
    dest = out / "blind" / name.replace("/", "_")
    dest.mkdir(exist_ok=True, parents=True)
    overview = []
    drive = []
    recover = []
    sine = []
    changes = []
    for j in range(ntrials):
        cache = {}
        for i, (k, u) in enumerate(scenario_set(j)):
            family = (
                k.split("_")[0]
                if k.startswith("axis")
                else "controlled"
                if k
                in [
                    "o",
                    "w",
                    "k",
                    "p",
                    "i",
                    "d",
                    "quiet",
                    "push",
                    "bias",
                    "taps",
                    "single",
                    "common",
                    "diff",
                ]
                else k
            )
            if family not in cache:
                cache[family] = distribution(970010 + j + 100 * i, j >= 4)
            c = cache[family].copy()
            if k.startswith("start"):
                c[0] = 1.071 if k == "start_p" else -0.961
                c[1] = (-1) ** j * 0.035
            if k in ["switch", "churn", "adapt"]:
                c[18] = 1
            y = run(args[0], c, u, *args[1:])[0]
            status = classify(y, len(u))
            row = {
                "name": name,
                "case": k,
                "trial": j,
                "status": status,
                "time": len(y) * 0.005,
                "numerical": int(status == "numerical"),
            }
            v = y[:, 18]
            w = y[:, 20]
            row.update(
                v_rmse=rms(v - y[:, 1]),
                yaw_rmse=rms(w - y[:, 2]),
                pitch_rms=rms(y[:, 19]),
                peak=abs(y[:, 19]).max(),
                iq2=0.005 * (y[:, 13:15] ** 2).sum(),
                iq_peak=abs(y[:, 13:15]).max(),
                sat=(abs(y[:, 11:13]) > 3.96).mean(),
                slip=rms(v - y[:, 8]),
                dx=y[-1, 17],
                odo=y[-1, 7] - y[0, 7],
                last=np.ptp(y[-200:, 17]),
                tail=rms(v[-200:]),
                capture=np.argmax(y[:, 22]) * 0.005 if y[:, 22].any() else np.nan,
                span=np.ptp(y[:, 17]),
            )
            overview.append(row)
            if (
                (k == "churn" and status != "time")
                or j == 0
                and k
                in [
                    "p",
                    "w",
                    "k",
                    "start_p",
                    "start_n",
                    "long",
                    "switch",
                    "adapt",
                    "fast",
                    "reverse",
                    "short",
                    "axis3_both",
                    "push",
                ]
            ):
                np.savez_compressed(
                    dest / ((k + str(j) if k == "churn" else k) + ".npz"),
                    c=c,
                    commands=u,
                    data=y,
                )
            if status != "time":
                continue
            if k.startswith(("axis", "crawl")) or k in [
                "reverse",
                "short",
                "step",
                "steer",
                "fast",
                "release",
            ]:
                start = (
                    140
                    if k.startswith(("axis", "crawl"))
                    else 160
                    if k in ("reverse", "short")
                    else 200
                )
                end = (
                    875
                    if k.startswith("axis")
                    else 960
                    if k.startswith("crawl")
                    else 610
                    if start == 200
                    else start + (480 if k == "short" else 800)
                )
                sub = y[start:end]
                sv = sub[-350:, 18]
                sw = sub[-350:, 20]
                f = sub[0, 1]
                z = sub[0, 2]
                signed = lambda a, b: a @ b / (a @ a) if a @ a else np.nan
                a = sv * np.sign(f)
                b = sw * np.sign(z)
                path = sub[-350:, 17]
                step = (path[20:] - path[:-20]) * np.sign(f)

                def first(x):
                    return np.argmax(x) * 0.005 if x.any() else np.nan

                drive.append(
                    dict(
                        name=name,
                        case=k,
                        j=j,
                        f=f,
                        w=z,
                        v_mean=sv.mean(),
                        yaw_mean=sw.mean(),
                        v_gain=signed(sub[:, 1], sub[:, 18]),
                        yaw_gain=signed(sub[:, 2], sub[:, 20]),
                        v_rms=rms(sv - f),
                        yaw_rms=rms(sw - z),
                        v_ripple=sv.std(),
                        yaw_ripple=sw.std(),
                        stop_frac=np.mean(step < 0.00010),
                        continuous=int(
                            abs(f) > 0
                            and 0.55 <= a.mean() / abs(f) <= 1.45
                            and np.mean(step < 0.00010) < 0.10
                        ),
                        v_delay=first(sub[:, 18] * np.sign(f) > 0.5 * abs(f)),
                        yaw_delay=first(sub[:, 20] * np.sign(z) > 0.5 * abs(z)),
                        v_pre=min(0, (sub[:40, 18] * np.sign(f)).min()),
                        peak_v=abs(sub[:, 18]).max(),
                        peak_yaw=abs(sub[:, 20]).max(),
                        v10=first(sub[:, 18] * np.sign(f) > 0.1 * abs(f)),
                        v90=first(sub[:, 18] * np.sign(f) > 0.9 * abs(f)),
                        curvature=rms(sw / sv - z / f)
                        if abs(f) > 0.1 and np.min(abs(sv)) > 0.07
                        else np.nan,
                        order14=abs((sv - sv.mean()) @ np.exp(-14j * sub[-350:, 37]))
                        * 2
                        / len(sv)
                        if np.ptp(sub[-350:, 37]) >= 6.283
                        else np.nan,
                    )
                )
            if k.startswith("sine"):
                axis = int(k[4])
                hz = float(k.split("_")[1])
                wave = np.exp(-2j * np.pi * hz * np.arange(1600) * 0.005)
                sub = y[160:1760]
                g = (sub[:, 18 + 2 * axis] @ wave) / (sub[:, 1 + axis] @ wave)
                sine.append(
                    dict(
                        name=name,
                        j=j,
                        axis=axis,
                        hz=hz,
                        mag=abs(g),
                        phase=np.angle(g, deg=True),
                        real=g.real,
                        cross=abs(
                            (sub[:, 20 - 2 * axis] @ wave) / (sub[:, 1 + axis] @ wave)
                        ),
                    )
                )
            if k == "adapt":
                for l, s in enumerate([140, 1680, 4550]):
                    b = y[s : s + 620]
                    changes.append(
                        dict(
                            name=name,
                            j=j,
                            block=l,
                            v=rms(b[:, 18] - b[:, 1]),
                            yaw=rms(b[:, 20] - b[:, 2]),
                        )
                    )
            q = []
            if len(k) == 1:
                q = list(events(k if j % 2 == 0 or k == "o" else k.upper()))
            if k in ("push", "bias", "taps", "single", "common", "diff"):
                q = [
                    (
                        200,
                        dict(bias=375, taps=455).get(k, 20),
                        0,
                        int(k == "diff"),
                        0,
                        0,
                    )
                ]
            if k in ("step", "steer", "release"):
                q = [(200, 410, u[200, 0], u[200, 1], 0, 0)]
            for index, (s, n, f, z, l, r) in enumerate(q):
                val = recovery(
                    (s, s + n),
                    y[:, 37],
                    y[:, 38],
                    v,
                    y[:, 4],
                    y[:, 19],
                    w,
                    y[:, 13:15],
                    y[:, 17],
                    np.unwrap(y[:, 27]),
                    f == 0 and (z != 0 or l * r < 0),
                )
                recover.append(
                    dict(name=name, case=k, j=j, event=index, **dict(zip(fields, val)))
                )
    for kind, data in [
        ("overview", overview),
        ("drive", drive),
        ("recovery", recover),
        ("sine", sine),
        ("changes", changes),
    ]:
        wr(dest / (kind + ".csv"), data)
    print(name, len(overview), sum(r["status"] == "time" for r in overview), flush=True)


if __name__ == "__main__":
    protocol(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 6)
