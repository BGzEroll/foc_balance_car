"""第一段起立及第一组低速用于拟合。第二段和最后一组只用于留出评价。"""

import csv
from itertools import product
from pathlib import Path

import numpy as np

import logs
from sim import config, run

a = logs.read(Path(__file__).with_name("ground.npz"))
lifts = np.where((a.mode[1:] == 1) & (a.mode[:-1] == 0))[0] + 1
moves = np.where((a.key[1:] == 109) & (a.key[:-1] != 109))[0] + 1


def segment(i, n):
    b = a[i : i + n]
    assert np.diff(b.seq).max() == 1
    return b


def report(c, b):
    u = np.column_stack([b.forward, b.turn])
    t = run(c, u)
    if len(t) < len(b):
        return np.full(9, 10.0)
    i = np.argmax(b.mode == 2)
    j = np.argmax(t[:, 22])
    rms = lambda x: np.sqrt(np.mean(x * x))
    return np.array(
        [
            rms(t[:, 3] - b.pitch),
            rms(t[:, 8] - b.v),
            rms(t[:, 13:15] - np.column_stack([-b.liq, b.riq])),
            abs(i - j) * 0.005,
            t[j, 8],
            np.max(abs(t[:, 13:15])),
            np.ptp(t[:, 7]),
            rms(t[:, 20] - b.yr),
            abs(t[-1, 7] - t[-200, 7]),
        ]
    )


def currents(c, b):
    u = np.column_stack([-b.lreq, b.rreq])
    t = run(c, np.zeros_like(u), np.roll(u, -1, axis=0), flags=4)
    n = min(len(t), 80)
    return np.sqrt(
        np.mean((t[1:n, 13:15] - np.column_stack([-b.liq, b.riq])[1:n]) ** 2)
    ), n


if __name__ == "__main__":
    print(lifts, moves)
    lifts = [segment(i, 220) for i in lifts]
    moves = [segment(i, 1300) for i in moves[[0, -1]]]
    for b in lifts:
        i = np.argmax(b.mode == 2)
        print(
            "physical",
            i * 0.005,
            b.pitch[0],
            b.v[i - 1],
            np.max(abs(b.liq)),
            np.ptp(b.x),
        )
    cols = [
        "pitch_rmse",
        "v_rmse",
        "iq_rmse",
        "capture_error",
        "transfer_v",
        "iq_peak",
        "range",
        "yaw_rate_rmse",
        "tail_offset",
    ]
    grid = []
    for strength, mu, lag, imu, cog, fr in product(
        [0.91, 1.03, 1.12],
        [0.45, 0.68, 0.9],
        [0.20, 0.50],
        [2, 4],
        [0.18, 0.55, 1],
        [0.03, 0.075],
    ):
        c = config(1.071, 0, mu, strength, 1, lag, imu, 0, cog, fr)
        z = report(c, lifts[0])
        score = z @ np.array([6, 2, 0.22, 4, 0, 0, 0, 0.06, 0])
        grid.append((score, c, z))
    scores = []
    for loss, c, z in sorted(grid, key=lambda x: x[0])[:18]:
        q = c.copy()
        q[0] = moves[0].pitch[0]
        r = report(q, moves[0])
        scores.append((loss + 2 * r[1] + 0.3 * r[2] + r[7], c))
    c = min(scores, key=lambda x: x[0])[1]
    print("chosen", c)
    np.savetxt(Path(__file__).parent / "fit.txt", c[None], fmt="%.6g")
    with open("calibration.csv", "w") as f:
        wr = csv.writer(f, lineterminator="\n")
        wr.writerow(["model", "task", "sample", *cols])
        for name, x in [("before", config(1.071)), ("after", c)]:
            for kind, tr in [("lift", lifts), ("motion", moves)]:
                for j, b in enumerate(tr):
                    q = x.copy()
                    if kind == "motion":
                        q[0] = b.pitch[0]
                    z = report(q, b)
                    print(name, kind, j, z.round(4), currents(q, b))
                    wr.writerow([name, kind, j, *z.round(5)])
