"""扩样对比停车。复用同一手柄评估中的五个主要工况。"""

import sys
from itertools import islice
from multiprocessing import Pool

from engine import model, np, out, run, status
from evaluation import paths
from metrics import braking, write


def test(arg):
    tag, j, seed = arg
    p, cfg = model(tag)
    rows = []
    for name, c, u, end in islice(paths(j, seed, True), 5):
        y = run(p, c, u, cfg)[0]
        r = {"model": tag, "j": j, "case": name, "status": status(y, len(u))}
        if r["status"] == "time":
            for n in [600, 1000]:
                z = y[end : end + n]
                b = braking(
                    z[:, 17],
                    z[:, 18],
                    z[:, 20],
                    z[:, 4],
                    z[:, 11:13].mean(1),
                    z[:, 13:15].mean(1),
                    (-1) ** j,
                )
                for k in (
                    "brake",
                    "back",
                    "v0",
                    "strict",
                    "restart",
                    "loose",
                    "net",
                    "travel",
                    "tail",
                ):
                    r[f"{k}_{n}"] = b[k]
        rows.append(r)
    return rows


if __name__ == "__main__":
    label, seed, n, *tags = sys.argv[1:]
    with Pool(8) as pool:
        data = [
            r
            for a in pool.map(
                test,
                [(m, j, int(seed)) for m in tags for j in range(int(n))],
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
            *[sum(np.isfinite(r["strict_" + n]) for r in s) for n in ("600", "1000")],
            np.round(
                np.percentile([r["back_1000"] for r in s], [50, 90, 95, 99, 100]), 4
            ),
        )
