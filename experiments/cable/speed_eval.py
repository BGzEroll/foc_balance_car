"""仿真手柄。分档长推，分方向统计。评价取物理速度，不用策略观测。"""

import sys
from multiprocessing import Pool

from joystick import playback

from engine import model, np, out, run, status
from evaluation import paths
from metrics import braking, first, write


def sweep(args):
    name, j, seed, long = args
    p, cfg = model(name)
    r = np.random.default_rng(seed + j)
    c = next(paths(j, seed, True))[1]
    c[22] = 0
    rows = []
    for force, levels in [
        (
            0,
            [
                0.012,
                0.025,
                0.04,
                0.06,
                0.1,
                0.15,
                0.2,
                0.25,
                0.3,
                0.36,
                0.42,
                0.48,
                0.54,
                0.6,
            ]
            if long
            else [0.025, 0.04, 0.1, 0.15, 0.3, 0.45, 0.6],
        ),
        (-0.08, [0.04, 0.15, 0.6]),
        (0.08, [0.04, 0.15, 0.6]),
    ]:
        for level in levels:
            for sign in [-1, 1]:
                end = 2200 if long else 960
                u = np.zeros((end + 610, 17), "f")
                raw = np.zeros((len(u), 2))
                raw[200:end, 0] = sign * (0.03 + 0.97 * level / 0.6)
                u[:, :2] = playback(raw, r)
                release = np.flatnonzero(u[:, 0] != 0)[-1] + 1
                u[:, 6] = sign * force
                u[:, 12] = 0.045
                y = run(p, c, u, cfg)[0]
                row = {
                    "model": name,
                    "j": j,
                    "force": force,
                    "target": round(level * sign, 4),
                    "cmd": u[400, 0],
                    "status": status(y, len(u)),
                }
                rows.append(row)
                if row["status"] != "time":
                    continue
                v = y[:, 18]
                i = release
                a = v[i - 600 if long else i - 300 : i]
                row.update(
                    mean=a.mean(),
                    error=a.mean() - u[400, 0],
                    ripple=a.std(),
                    yaw=abs(y[i - 300 : i, 20]).mean(),
                    first=first(sign * v[200:i] > 0.9 * level),
                    early=sign * v[350:450].mean(),
                    hold_peak=max(sign * v[200:i]),
                    gain=sign * v[200:420].mean() / level,
                )
                z = y[i : i + 600]
                row.update(
                    braking(
                        z[:, 17],
                        z[:, 18],
                        z[:, 20],
                        z[:, 4],
                        z[:, 11:13].mean(1),
                        z[:, 13:15].mean(1),
                        sign,
                    )
                )
    return rows


def summary(rows):
    for name in dict.fromkeys(a["model"] for a in rows):
        b = [a for a in rows if a["model"] == name]
        print(name, "fails", sum("error" not in a for a in b), len(b))
        for force in [0, -0.08, 0.08]:
            z = [a for a in b if a["force"] == force and "error" in a]
            if not z:
                continue
            print(
                force,
                "MAE P90",
                np.round(
                    [
                        np.mean([abs(a["error"]) for a in z]),
                        np.percentile([abs(a["error"]) for a in z], 90),
                    ],
                    4,
                ),
                "medians",
                np.round(
                    [
                        np.median(
                            [
                                np.sign(a["target"]) * a["mean"]
                                for a in z
                                if abs(a["target"]) == f
                            ]
                        )
                        for f in sorted({abs(a["target"]) for a in z})
                    ],
                    4,
                ),
                "strict",
                sum(np.isfinite(a["strict"]) for a in z),
                len(z),
                flush=True,
            )


if __name__ == "__main__":
    label, seed, n, long, *tags = sys.argv[1:]
    with Pool(8) as pool:
        rows = [
            a
            for b in pool.map(
                sweep,
                [(tag, j, int(seed), int(long)) for tag in tags for j in range(int(n))],
                chunksize=1,
            )
            for a in b
        ]
    write(out / (label + ".csv"), rows)
    summary(rows)
