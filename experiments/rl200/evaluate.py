"""评估初态、指令和扰动独立冻结。选优与最终测试使用不同随机流。"""

import csv
import json
import sys
from pathlib import Path

import numpy as np

from fields import PITCH, SPEED, YAW_RATE
from sim import calibrated, out, r15, run

cfg = calibrated()
cases = [
    "still",
    "step",
    "low",
    "brake",
    "yaw",
    "reverse",
    "blend",
    "grip",
    "lag",
    "weak",
    "shock",
    "recovery",
    "support_p",
    "support_n",
    "ride_p",
    "ride_n",
    "long",
]


def scenario(case, seed):
    rng = np.random.default_rng(seed)
    c = cfg.copy()
    c[0] = rng.uniform(-0.045, 0.045)
    c[1] = rng.uniform(-0.10, 0.10)
    c[2:5] = rng.uniform([0.57, 0.89, 0.92], [0.85, 1.07, 1.04])
    c[5:10] = [
        rng.uniform(0.22, 0.76),
        rng.integers(2, 6),
        rng.uniform(-0.016, 0.016),
        rng.uniform(0.13, 0.64),
        rng.uniform(0.035, 0.09),
    ]
    c[10] = rng.uniform(-3, 3)
    c[11] = rng.uniform(7.45, 8.22)
    sign = 1 if seed % 2 else -1
    n = 14400 if case == "long" else 1400
    u = np.zeros((n, 2), "f")
    if case.startswith(("ride", "support")):
        c[0] = 1.071 if case.endswith("p") else -0.961
        c[1] = 0
    if case == "recovery":
        c[0] = sign * 0.46
    if case == "step":
        u[180:580, 0] = 0.20
    if case == "low":
        u[220:820, 0] = 0.056
    if case == "brake":
        u[160:460, 0] = 0.21
        u[650:950, 0] = -0.17
    if case == "yaw":
        u[160:510, 1] = 0.86
        u[545:880, 1] = -0.86
    if case == "reverse":
        u[160:960, 0] = np.repeat([0.15, -0.15] * 8, 50)
    if case in ("blend", "grip", "lag", "weak", "shock", "ride_p", "ride_n", "long"):
        for i in range(0, n, 1200):
            u[i + 300 : i + 570] = [0.14, 0.43]
            u[i + 700 : i + 950] = [-0.14, -0.58]
    if case == "grip":
        c[2] = 0.28
    if case == "lag":
        c[5:7] = [2.5, 7]
    if case == "weak":
        c[4] = 0.72
    if case == "shock":
        c[12:14] = [sign * 1.25, 3.16]
    if case == "long":
        tm = np.arange(n) * 0.005
        u[:, 0] += 0.075 * np.sin(tm * 3.1)
        u[:, 1] += 0.26 * np.sin(tm * 2.5)
        u[-400:] = 0
    return c, u * sign


def rms(x):
    return float(np.mean(x * x) ** 0.5)


def gain(x, y):
    return float(x @ y / (x @ x)) if x @ x > 0 else 0.0


def metrics(t, case, n):
    alive = len(t) == n and np.isfinite(t).all() and not t[:, 23].any()
    if t.shape[1] > 28:
        alive = alive and not t[-1, 28:30].any()
    support = case.startswith(("support", "ride"))
    skip = 280 if support or case == "recovery" else 100
    b = t[skip:] if len(t) > skip else t
    v, w = b[:, SPEED], b[:, YAW_RATE]
    u, r = b[:, 1], b[:, 2]
    p = b[:, PITCH]
    err = rms(v - u)
    ye = rms(w - r)
    vg = gain(u, v)
    wg = gain(r, w)
    req = t[:, 11:13]
    iq = t[:, 13:15]
    idx = np.flatnonzero((np.abs(t[:-1, 1]) > 0.04) & (np.abs(t[1:, 1]) < 0.001)) + 1
    brakes = []
    times = []
    for i in idx:
        y = t[i : i + 200]
        if len(y) < 200 or np.any(y[:, 1] != 0):
            continue
        ok = np.where(
            np.convolve((abs(y[:, 18]) > 0.025).astype(int), np.ones(30), "valid") == 0
        )[0]
        j = ok[0] if len(ok) else len(y) - 1
        brakes.append(abs(y[j, 17] - y[0, 17]))
        times.append(j * 0.005)
    dx = np.ptp(t[-200:, 17])
    do = np.ptp(t[-200:, 7])
    ok = np.flatnonzero(
        np.convolve((abs(t[:, PITCH]) < 0.16).astype(int), np.ones(60), "valid") >= 60
    )
    recover = len(ok) > 0 and ok[0] <= 260
    full = (
        alive
        and recover
        and rms(p) < 0.105
        and err < 0.105
        and ye < 0.46
        and dx < 0.047
    )
    if (u != 0).any():
        full = full and 0.42 < vg < 1.48
    if (r != 0).any():
        full = full and 0.48 < wg < 1.5
    if case == "still":
        full = full and abs(t[-1, 17]) < 0.08
    return {
        "fell": int((not alive or (abs(p) > 0.8).any()) and (not support or recover)),
        "no_rise": int(support and not recover),
        "alive": int(alive),
        "passed": int(full),
        "duration": len(t) * 0.005,
        "numerical": int(not np.isfinite(t).all() or t[:, 23].any()),
        "recover": int(recover),
        "recover_s": ok[0] * 0.005 if len(ok) else -1,
        "v_rmse": err,
        "yaw_rmse": ye,
        "v_gain": vg,
        "yaw_gain": wg,
        "drift": dx,
        "odo_drift": do,
        "travel": t[-1, 17],
        "odo": t[-1, 7] - t[0, 7],
        "brake_m": np.mean(brakes) if brakes else "",
        "brake_s": np.mean(times) if times else "",
        "pitch_peak": abs(t[:, PITCH]).max(),
        "pitch_rms": rms(p),
        "iq2": np.sum(iq**2) * 0.005,
        "sat": np.mean(abs(req) > 3.96),
        "iq_peak": abs(iq).max(),
        "jitter": rms(np.diff(req, axis=0)) if len(req) > 1 else 0,
    }


def actor(name):
    if name == "lqi":
        return None, 19, 24, 1
    if name in ("policy555", "policy731"):
        return np.load(Path(__file__).with_name(name + ".npy")), 19, 24, 1
    if name == "parent":
        return r15(), 19, 24, 1
    saved = out / name
    local = Path(__file__).with_name("full") / (name + ".npy")
    if not (saved / "best.npy").exists() and local.is_file():
        p = np.load(local)
        return p, 19, {1130: 24, 5570: 64, 19330: 128}[len(p)], 1
    par = (
        json.loads((saved / "params.json").read_text())
        if (saved / "params.json").exists()
        else {"d": 19, "w": 24, "flags": 1}
    )
    return np.load(saved / "best.npy"), par["d"], par["w"], par["flags"]


def test(name, split, count, save=False):
    actor_args = actor(name)
    rows = []
    for i, case in enumerate(cases if split == "test" else cases[:-1]):
        for j in range(count):
            seed = (802417 if split == "test" else 420034) + i * 100 + j
            c, u = scenario(case, seed)
            t = run(c, u, *actor_args)
            rows.append(
                dict(name=name, case=case, seed=seed, **metrics(t, case, len(u)))
            )
            if save:
                np.savez_compressed(
                    out / f"{split}_{name}_{case}_{j}.npz",
                    data=t,
                    settings=c,
                    command=u,
                )
    with open(out / f"{split}_{name}.csv", "w") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(
        name,
        sum(r["alive"] for r in rows),
        sum(r["passed"] for r in rows),
        len(rows),
        "failed",
        " ".join(r["case"] for r in rows if not r["passed"])[:120],
        flush=True,
    )


if __name__ == "__main__":
    for name in sys.argv[3:]:
        test(name, sys.argv[1], int(sys.argv[2]), sys.argv[1] == "test")
