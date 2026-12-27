"""第一批 m 拟合，反序 n 和其它批次留出，分开评估同请求和独立闭环。"""

import csv
import itertools
import sys

from vehicle import read

from evaluate import cfg
from sim import np, out, run


def settings(b, bias, drag, friction, grip, ratio):
    c = np.zeros(26, "f")
    c[:15] = cfg
    c[0] = b.pitch[0] - bias
    c[1] = b.rate[0]
    c[2] = grip
    c[4] = ratio
    c[9] = friction
    c[11] = b.volt.mean()
    c[15] = b.roll.mean()
    c[21] = bias
    c[22] = drag
    return c


def segment(batch):
    a, _, net = read(out / batch)
    for i in np.flatnonzero(
        (a.owner == 2) & np.isin(a.key, [109, 110]) & (a.key != np.roll(a.key, 1))
    ):
        ids = (a.seq >= a.seq[i]) & (a.seq < a.seq[i] + 1300)
        b = a[ids]
        if len(b) == 1300:
            yield (
                b,
                np.load(out / batch / f"vectors{net[i]}.npz")["weights"],
                int(net[i]),
            )


def metrics(b, y):
    f = b.forward
    w = b.turn
    return np.array(
        [
            y[f > 0.06, 0].mean(),
            y[f < -0.06, 0].mean(),
            y[w > 0, 1].mean(),
            y[w < 0, 1].mean(),
            np.ptp(y[-200:, 2]),
            y[-1, 2] - y[0, 2],
            np.mean([abs(y[i + 80, 2] - y[i, 2]) for i in [420, 730]]),
        ]
    )


def compare(b, p, c, replay=False):
    u = np.column_stack((b.forward, b.turn))
    y = run(c, u, p)
    if len(y) != len(b):
        return [999] + [np.nan] * 11
    measured = metrics(b, np.stack([b.v, b.yr, b.x], 1))
    pred = metrics(b, y[:, [8, 6, 7]])
    diff = pred - measured
    cost = np.linalg.norm(diff / [0.02, 0.02, 0.12, 0.12, 0.015, 0.045, 0.015])
    rms = lambda x: np.mean(x * x) ** 0.5
    iq = np.stack([-b.liq, b.riq], 1)
    replay_error = []
    if replay:
        for i in range(0, 1241, 100):
            j = slice(i, i + 60)
            data = b[j]
            q = c.copy()
            q[0] = data.pitch[0] - c[21]
            q[1] = data.rate[0]
            q[23] = data.v[0]
            tr = run(q, u[j], np.stack([data.act_l, data.act_r], 1), flags=4)
            replay_error.extend((tr[2:, 13:15] - iq[j][2 : len(tr)]).ravel())
    return [
        cost,
        *pred,
        rms(b.v - y[:, 8]),
        rms(b.yr - y[:, 6]),
        rms(y[:, 13:15] - iq),
        rms(np.array(replay_error)) if replay else 0,
    ]


if __name__ == "__main__":
    b, p, _ = next(segment("batch1"))
    if len(sys.argv) == 1:
        with open(out / "fit.csv", "w") as f:
            for z in itertools.product(
                [-0.04, -0.02, 0, 0.02, 0.04],
                [-0.08, 0, 0.08],
                [0.04, 0.075, 0.11],
                [0.48, 0.68, 0.9],
                [0.92, 1, 1.08],
            ):
                print(*z, *compare(b, p, settings(b, *z)), sep=",", file=f)
    else:
        scores = np.loadtxt(out / "fit.csv", delimiter=",")
        best = scores[np.argmin(scores[:, 5]), :5]
        print("selected", best)
        with open("holdout.csv", "w") as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(
                [
                    "batch",
                    "net",
                    "seq",
                    "case",
                    "source",
                    "loss",
                    "pos",
                    "neg",
                    "yawp",
                    "yawn",
                    "stop",
                    "travel",
                    "brake",
                    "v_rmse",
                    "yaw_rmse",
                    "iq_rmse",
                    "replay",
                ]
            )
            for batch in sys.argv[1:]:
                for b, p, k in segment(batch):
                    desc = [batch, k, b.seq[0], chr(b.key[0])]
                    w.writerow(
                        desc
                        + [
                            "measured",
                            0,
                            *metrics(b, np.stack([b.v, b.yr, b.x], 1)),
                            0,
                            0,
                            0,
                            0,
                        ]
                    )
                    for label, z in [("base", [0, 0, 0.075, 0.68, 1]), ("fit", best)]:
                        w.writerow(
                            desc + [label] + compare(b, p, settings(b, *z), True)
                        )
