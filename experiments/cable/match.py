"""同对象固定作用点，横跨松弛、张紧和受力解除，按实际入刹速率匹配。"""

import sys
from multiprocessing import Pool

from objects import domain, floor_family

from engine import model, np, out, run, status
from metrics import braking, write


def trial(arg):
    tag, j = arg
    p, cfg = model(tag)
    rng = np.random.default_rng(623751 + j // 2)
    c = floor_family(domain(rng, 1, j % 6 >= 4), rng)
    s = (-1) ** j
    rows = []
    for k in ["no_line", "pull", "loose", "release"]:
        for mag in [0.115, 0.135, 0.15, 0.17, 0.19, 0.22, 0.29, 0.36, 0.43, 0.5, 0.6]:
            u = np.zeros((1540, 17), "f")
            u[120:340, 0] = s * mag
            u[:, 12:14] = [0.042, 0.022]
            if k == "pull":
                u[340:, 6] = 0.08
            if k == "release":
                u[:840, 6] = 0.08
            if k == "loose":
                u[:, 7:12] = [1, 0, 0.11, 1, 0.08]
                u[:, 14] = 0.08
            y = run(p, c, u, cfg)[0]
            ok = status(y, len(u))
            row = dict(model=tag, j=j, case=k, sign=s, mag=mag, status=ok)
            if ok == "time":
                t = y[340:]
                row.update(
                    gain=y[120:340, 18].mean() / (s * mag),
                    **braking(
                        t[:, 17],
                        t[:, 18],
                        t[:, 20],
                        t[:, 4],
                        t[:, 11:13].mean(1),
                        t[:, 13:15].mean(1),
                        s,
                    ),
                )
                if k == "release":
                    row["unload"] = abs(t[500:, 17] - t[500, 17]).max()
            rows.append(row)
    return rows


if __name__ == "__main__":
    with Pool(12) as pool:
        rows = [
            r
            for block in pool.map(
                trial, [(m, j) for m in sys.argv[1:] for j in range(20)], chunksize=1
            )
            for r in block
        ]
    write(out / "paired.csv", rows)
