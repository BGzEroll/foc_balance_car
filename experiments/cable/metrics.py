"""同一时钟下对齐归零，里程方向为行驶正向。时间单位 s，位移 m。"""

import csv
from pathlib import Path

import numpy as np


def write(p, rows):
    rows = list(rows)
    with Path(p).open("w") as f:
        w = csv.DictWriter(
            f,
            fieldnames=list(dict.fromkeys(k for r in rows for k in r)),
            lineterminator="\n",
        )
        w.writeheader()
        w.writerows(rows)


def rms(a):
    return np.sqrt(np.mean(a**2))


def first(mask):
    return np.argmax(mask) * 0.005 if mask.any() else np.nan


def settle(mask, n):
    runs = np.flatnonzero(np.convolve(mask.astype(int), np.ones(n), "valid") == n)
    if not len(runs):
        return np.nan, 0, 0.0
    j = runs[0]
    bad = np.flatnonzero(
        np.convolve((~mask).astype(int), np.ones(3), "valid")[j + n :] == 3
    )
    return (
        j * 0.05,
        int(len(bad) > 0),
        (0.05 * (len(mask) - j if not len(bad) else bad[0] + n)),
    )


def braking(x, v, w, rate, cmd, iq, direction):
    def avg(a):
        return a.reshape(-1, 10).mean(1)

    x = (x - x[0]) * direction
    v = v * direction
    path = np.r_[0, avg(x), x[-1]]
    travel = abs(np.diff(path)).sum()
    far = x.argmax()
    zero = first(v <= 0)
    blocks, spin, tilt = map(avg, [v, w, rate])
    strict, restart, held = settle(
        (abs(blocks) < 0.009) & (abs(spin) < 0.045) & (abs(tilt) < 0.09), 8
    )
    loose, again, _ = settle((abs(blocks) < 0.03) & (abs(spin) < 0.1), 6)
    return dict(
        v0=v[0],
        peak=max(v),
        peak_time=np.argmax(v) * 0.005,
        extra_time=(v > v[0]).sum() * 0.005,
        zero=zero,
        brake=max(x),
        back=max(x) - min(x[far:]),
        reverse=max(0, -min(v)),
        travel=travel,
        net=x[-1],
        extra=travel - abs(x[-1]),
        strict=strict,
        restart=restart,
        held=held,
        loose=loose,
        again=again,
        final_v=np.mean(v[-80:]),
        tail=rms(v[-80:]),
        w_tail=rms(w[-80:]),
        rate_tail=rms(rate[-80:]),
        drift=np.ptp(x[-80:]),
        ptp=np.ptp(v[-80:]),
        req0=cmd[0],
        reqmax=max(abs(cmd)),
        iq0=iq[0],
        iqmax=max(abs(iq)),
    )
