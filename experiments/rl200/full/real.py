"""从实车原始流选取起立和固定命令序列。位置单位 m，仅有轮式里程。"""

import csv

import numpy as np
from suite import stop_columns, stops, window
from vehicle import read

from sim import out


def wr(name, cols, rows):
    with open(name + ".csv", "w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(cols.split() if isinstance(cols, str) else cols)
        w.writerows(rows)


def track(q, y):
    y = y * np.sign(q)
    peak = y.max() - abs(q)
    return [
        y.mean() / abs(q),
        y[-40:].mean() - abs(q),
        peak,
        window(y > 0.5 * abs(q), 5),
    ]


def arms(f, w, v, yr, x):
    controls = []
    for a, b, z in [(f, v, 0.065), (w, yr, 0.28)]:
        for q in [z, -z]:
            controls.extend(track(q, b[np.isclose(a, q)]))
    straight = abs(f) > 0.06
    turn = np.where(abs(w) > 0)[0]
    rev = np.isclose(abs(f), 0.048)
    return [
        *controls,
        np.sqrt(np.mean(yr[straight] ** 2)),
        np.ptp(x[turn]),
        f[rev] @ v[rev] / (f[rev] @ f[rev]),
        np.ptp(x[-200:]),
        x[-1] - x[0],
    ]


def real():
    rises = []
    motion = []
    brakes = []
    samples = {}
    segments = []
    for batch, names in [
        ("first", ["policy555"] * 3),
        ("batch1", ["policy555", "cem1", "nom1"]),
        ("batch2", ["policy555", "fit2", "fit1"]),
    ]:
        a, _events, net = read(out / batch)
        for i in np.flatnonzero((a.mode == 1) & (np.roll(a.mode, 1) != 1)):
            b = a[i : i + 600]
            name = names[net[i]] if a.owner[i] == 2 else "lqi"
            first = lambda z: np.flatnonzero(z)[0] * 0.005 if z.any() else np.nan
            s = np.sign(b.pitch[0])
            rises.append(
                [
                    batch,
                    name,
                    int(b.seq[0]),
                    b.pitch[0],
                    first(b.mode == 2),
                    first(s * b.pitch < 0),
                    max(0, (-s * b.pitch).max()),
                    np.ptp(b.x),
                    window(
                        (abs(b.pitch) < 0.06)
                        & (abs(b.v) < 0.035)
                        & (abs(b.rate) < 0.25),
                        60,
                    ),
                    max(abs(b.liq).max(), abs(b.riq).max()),
                    b.volt.mean(),
                ]
            )
            samples[f"{batch}_rise_{a.seq[i]}"] = b
        for i in np.flatnonzero(
            np.isin(a.key, [109, 110, 107]) & (a.key != np.roll(a.key, 1))
        ):
            b = a[(a.seq >= a.seq[i]) & (a.seq < a.seq[i] + 1300)]
            name = names[net[i]] if a.owner[i] else "lqi"
            key = chr(b.key[0])
            desc = [batch, name, a.owner[i], a.seq[i], key]
            segments.append([*desc, len(b)])
            samples[f"{batch}_{key}_{a.seq[i]}"] = b
            if len(b) != 1300 or key == "k":
                continue
            motion.append(
                [
                    *desc,
                    *arms(b.forward, b.turn, b.v, b.yr, b.x),
                    b.volt.mean(),
                    np.sqrt(np.mean(b.pitch**2)),
                    np.mean(b.roll),
                    np.sqrt(np.mean((b.liq**2 + b.riq**2) * 0.5)),
                    np.sum(b.liq**2 + b.riq**2) * 0.005,
                    *[
                        max(abs(b["l" + s]).max(), abs(b["r" + s]).max())
                        for s in ["req", "ref", "iq"]
                    ],
                ]
            )
            for data in stops(b.forward, b.x, b.v, np.unwrap(b.yaw)):
                if data[0] == 940:
                    continue
                brakes.append(desc + data)
    prefix = ["batch", "model", "owner", "seq", "cmd"]
    wr("segments", prefix + ["received"], segments)
    wr(
        "rise",
        "batch model seq pitch capture cross overshoot range stable peak volt",
        rises,
    )
    wr(
        "road",
        prefix
        + [
            x + "_" + y
            for x in ["f", "b", "l", "r"]
            for y in ["gain", "steady", "over", "delay"]
        ]
        + [
            "straight_yaw",
            "turn_travel",
            "short_gain",
            "stop",
            "drift",
            "volt",
            "pitch_rms",
            "roll",
            "iq_rms",
            "iq2",
            "request",
            "target",
            "actual",
        ],
        motion,
    )
    wr("brake", prefix + ["frame", *stop_columns], brakes)
    np.savez_compressed("road.npz", **samples)


if __name__ == "__main__":
    real()
