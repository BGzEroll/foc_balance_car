"""在仿真独立试次上离线匹配入刹真速度。每次只发送恒定请求，回中后观察 5 s。"""

import sys
from multiprocessing import Pool

from engine import model, np, out, run, status
from evaluation import paths
from metrics import braking, write


def trial(args):
    name, j, seed = args
    p, cfg = model(name)
    q, base = model("catch/g008.npy")
    rows = []
    for label, c, u, end in paths(j, seed, True):
        if label not in ("pulse", "start+", "start-"):
            continue
        assert not u[:, :2].any()
        y = run(p, c, u, cfg)[0]
        y0 = run(q, c, u, base)[0]
        rows.append(
            {
                "name": name,
                "j": j,
                "test": label,
                "status": status(y, len(u)),
                "equal": int(np.array_equal(y, y0)),
                "peak_rate": max(abs(y[:, 4])),
                "span": np.ptp(y[:, 17]),
            }
        )
    c = next(paths(j, seed, True))[1]
    c[22] = 0
    for v in [0.10, 0.18, 0.30, 0.42]:
        sign = (-1) ** j
        u = np.zeros((2000, 17), "f")
        low, high = 0, 0.60
        best = None
        for i in range(8):
            cmd = (low + high) * 0.5
            u[120:1000, 0] = cmd * sign
            y = run(p, c, u[:1001], cfg)[0]
            assert status(y, 1001) == "time"
            speed = sign * y[-1, 18]
            if best is None or abs(speed - v) < best[0]:
                best = abs(speed - v), cmd
            if speed < v:
                low = cmd
            else:
                high = cmd
        u[120:1000, 0] = best[1] * sign
        y = run(p, c, u, cfg)[0]
        row = {
            "name": name,
            "j": j,
            "test": "match",
            "status": status(y, len(u)),
            "target": sign * v,
            "command": sign * best[1],
            "gap": best[0],
        }
        if row["status"] == "time":
            z = y[1000:]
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
        rows.append(row)
    return rows


if __name__ == "__main__":
    label, seed, n, *tags = sys.argv[1:]
    with Pool(8) as pool:
        rows = [
            r
            for seq in pool.map(
                trial,
                [(name, j, int(seed)) for name in tags for j in range(int(n))],
                chunksize=1,
            )
            for r in seq
        ]
    write(out / (label + ".csv"), rows)
