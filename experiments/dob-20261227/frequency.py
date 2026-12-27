"""由实际参考与滤波前测量的充分统计量复算复频响。"""

import json

import numpy as np

from metrics import rms, root, save


def fits(path):
    p = np.load(path)
    meta = json.loads(str(p["meta"]))
    for l in meta["log"]:
        if not l.startswith("CURRENT "):
            continue
        axis, side, f, n, s, c, ss, cc, sc, y, ys, yc, u, us, uc = map(float, l.split()[1:])
        if not n:
            continue
        a, b, _ = np.linalg.solve([[ss, sc, s], [sc, cc, c], [s, c, n]], [[ys, us], [yc, uc], [y, u]])
        out = a[0] + 1j * b[0]
        ref = a[1] + 1j * b[1]
        yield {
            "batch": path.parent.name,
            "run": path.stem,
            "axis": int(axis),
            "wheel": int(side),
            "hz": f,
            "n": n,
            "pi_gain": abs(out / ref),
            "pi_angle": np.angle(out / ref, deg=True),
            "request_gain": abs(out / 0.22),
            "request_angle": np.angle(out, deg=True),
            "ref_gain": abs(ref / 0.22),
        }


if __name__ == "__main__":
    rows = []
    steps = []
    for f in sorted([*root.glob("data/q[89]/*.npz"), *root.glob("data/q10/*.npz")]):
        if f.stem.startswith("step"):
            for side in [0, 1]:
                log = json.loads(str(np.load(f)["meta"]))["log"]
                points = [line.split() for line in log if line.startswith("POINT ")]
                if len(points) != 500 or any(len(row) != 7 for row in points):
                    print("不完整阶跃，整段另测", f.stem, len(points))
                    break
                a = np.array([list(map(float, row[2:])) for row in points if int(row[1]) == side])
                if not len(a):
                    continue
                t = a[:, 0]
                y = a[:, 3] * (1 if side else -1)
                t0 = t[np.flatnonzero(t >= 4000)[0]]
                rise = [
                    next((x for x, val in zip(t, y) if t0 <= x < 12000 and val > level), np.nan)
                    for level in (0.05, 0.45)
                ]
                steps.append(
                    {
                        "batch": f.parent.name,
                        "run": f.stem,
                        "wheel": side,
                        "rise_us": rise[1] - rise[0],
                        "peak": max(y[(t >= 4000) & (t < 12000)]),
                        "tail": np.mean(y[(t >= 9000) & (t < 12000)]),
                        "id_rms": rms(a[:, 2]),
                    }
                )
        elif f.stem.startswith(("probe", "dprobe", "sweep")):
            rows.extend(fits(f))
    save(root / "frequency.csv", rows)
    save(root / "steps.csv", steps)
