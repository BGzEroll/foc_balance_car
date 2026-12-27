"""统一的回静止判据。使用 MCU 和仿真观测，不修改控制律。"""

import numpy as np

from read import read
from road import events

count = 0.0325 * 2 * np.pi / 4096


def rms(y):
    return np.mean(np.square(y)) ** 0.5


def blocks(x):
    n = len(x) // 10
    return np.mean(x[: n * 10].reshape(n, 10), 1)


def recovery(q, a, b, v, r, p, yr, iq, x, yaw, turn):
    # 前 100 ms 取基准，各自 50 ms 均值减少量化边界来回计数。
    start, end = q
    i = slice(start - 20, start)
    s = slice(start, end + 100)
    left = (a[s] - a[i].mean()) * 0.0325
    right = (b[s] - b[i].mean()) * 0.0325
    coherent = (right - left) / 2 if turn else (left + right) / 2
    travel = np.unwrap(yaw) if turn else x
    speed = yr if turn else v
    amp = np.max(abs(travel[s] - travel[i].mean()))
    activity = rms(iq[s] - iq[i].mean(0))
    rate = yr if turn else r
    ok = (
        amp > (0.004 if turn else 0.0005)
        and abs(coherent).max() > 4 * count
        and abs(blocks(speed[s])).max() > (0.018 if turn else 0.0025)
        and max(abs(rate[s])) > 0.012
        and activity > 0.016
    )
    t = slice(end, end + 400)
    z = blocks(travel[t])
    z -= travel[end]
    d = np.diff(np.r_[0, z])
    velocity = blocks(speed[t])
    sign = np.sign(d[abs(d) > (0.0012 if turn else 3 * count)])
    extra = np.sum(abs(d)) - abs(z[-1])
    stable = (
        (abs(blocks(v[t])) < 0.009)
        & (abs(blocks(yr[t])) < 0.045)
        & (abs(blocks(r[t])) < 0.09)
    )
    idx = np.flatnonzero(np.convolve(stable.astype(int), np.ones(8), "valid") == 8)
    j = idx[0] if len(idx) else None
    resume = bool(
        j is not None
        and np.any(np.convolve((~stable).astype(int), [1, 1, 1], "valid")[j + 8 :] == 3)
    )
    return [
        int(ok),
        amp,
        activity,
        speed[end],
        abs(z).max(),
        z[-1],
        np.sum(abs(d)),
        extra,
        np.sum(np.diff(sign) != 0),
        rms(velocity[-10:]) / (rms(velocity[:10]) + 1e-7),
        j * 0.05 if j is not None else np.nan,
        int(j is None),
        int(resume),
        rms(v[t][-100:]),
        rms(r[t][-100:]),
        rms(yr[t][-100:]),
        np.ptp(z[-10:]),
        yaw[end + 399] - yaw[end],
    ]


fields = "valid amplitude delta_iq v0 max_d net travel extra reversals decay stop missed restart v_rms rate_rms yaw_rms drift dyaw".split()


def ground(name):
    a = read(name)
    for i in np.flatnonzero(
        (a.key != np.roll(a.key, 1))
        & np.isin(a.key, [ord(k) for k in "owWkKpPiIdDgGy"])
    ):
        key = chr(a.key[i])
        for j, (s, n, f, w, l, r) in enumerate(events(key)):
            start = a.seq[i] + s
            end = start + n
            b = a[(a.seq >= start - 40) & (a.seq < end + 400)]
            if (
                len(b) != 440 + n
                or not np.all(b.mode == 2)
                or not np.all(b.key == ord(key))
            ):
                continue
            vals = recovery(
                (40, 40 + n),
                b.al,
                b.ar,
                b.v,
                b.rate,
                b.pitch,
                b.yr,
                np.stack([-b.liq, b.riq], 1),
                b.x,
                np.unwrap(b.yaw),
                f == 0 and (w != 0 or l * r < 0),
            )
            yield [
                name,
                "lqi" if b.owner[0] == 0 else str(b.net[0]),
                start,
                key,
                j,
                n,
                f,
                w,
                l,
                r,
                *vals,
            ]


if __name__ == "__main__":
    import csv
    import sys

    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(
        [
            "batch",
            "slot",
            "seq",
            "key",
            "event",
            "frames",
            "v",
            "turn",
            "il",
            "ir",
            *fields,
        ]
    )
    for name in sys.argv[1:]:
        writer.writerows(ground(name))
