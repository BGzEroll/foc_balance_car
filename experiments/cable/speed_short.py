"""在相同物理对象和力下复现实车的短行程。"""

import sys
from multiprocessing import Pool

from engine import model, np, out, run, status
from evaluation import paths
from metrics import braking, write


def test(args):
    tag, seed, j = args
    p, cfg = model(tag)
    rows = []
    for f, n in [(0.04, 560), (0.10, 360), (0.15, 220), (0.24, 160)]:
        for load in [-0.08, 0, 0.08]:
            c = next(paths(j, seed, True))[1]
            c[22] = 0
            c[35] *= 1.55
            d = (-1) ** j
            u = np.zeros((n + 1080, 17), "f")
            u[480 : 480 + n, 0] = d * f
            u[:, 6] = load * d
            u[:, 12] = 0.045
            y = run(p, c, u, cfg)[0]
            t = 480 + n
            r = {
                "model": tag,
                "j": j,
                "level": f,
                "load": load,
                "status": status(y, len(u)),
            }
            rows.append(r)
            if r["status"] != "time":
                continue
            z = y[t:]
            r.update(
                last=y[t - 100 : t, 18].mean() * d,
                avg=y[480:t, 18].mean() * d,
                top=max(y[480:t, 18] * d),
                **braking(
                    z[:, 17],
                    z[:, 18],
                    z[:, 20],
                    z[:, 4],
                    z[:, 11:13].mean(1),
                    z[:, 13:15].mean(1),
                    d,
                ),
            )
    return rows


if __name__ == "__main__":
    label, seed, n, *tags = sys.argv[1:]
    with Pool(8) as pool:
        data = [
            r
            for a in pool.map(
                test,
                [(m, int(seed), j) for m in tags for j in range(int(n))],
                chunksize=1,
            )
            for r in a
        ]
    write(out / (label + ".csv"), data)
    for m in tags:
        s = [r for r in data if r["model"] == m and r["status"] == "time"]
        print(
            m,
            len(s),
            sum(np.isfinite(r["strict"]) for r in s),
            np.round(
                [
                    np.median(
                        [r["last"] for r in s if r["level"] == v and r["load"] == f]
                    )
                    for v in [0.04, 0.1, 0.15, 0.24]
                    for f in [-0.08, 0, 0.08]
                ],
                3,
            ),
            flush=True,
        )
