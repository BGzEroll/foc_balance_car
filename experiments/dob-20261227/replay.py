"""以实测不等间隔的角度和观测器输入电流回放原三阶离散更新。"""

import numpy as np
from scipy.signal import savgol_filter

from metrics import read, rms, root, save, step


def replay(x, p):
    quiet, moving, v0, b = p
    t = x["us"].view("i4") * 1.0e-6
    angle = np.unwrap(x["raw"] * step)
    v = err = d = 0.0
    result = []
    for dt, da, iq in zip(np.diff(t), np.diff(angle), x["iq"][1:].astype(float)):
        w = 2 * np.pi * (quiet + (moving - quiet) * min(abs(v) / v0, 1))
        a = iq * b + d
        r = err + da - (v + 0.5 * dt * a) * dt
        pole = 1 / (1 + w * dt)
        g = 1 - pole
        err = pole**3 * r
        v += a * dt + 1.5 * g**2 * (1 + pole) * r / dt
        d += g**3 * r / dt**2
        result.append((v, d / b))
    v, d = np.array(result).T
    sel = t[1:] > 0.055
    u = np.arange(0, t[-1], 0.00025)
    deriv = savgol_filter(np.interp(u, t, angle), 61, 3, deriv=1, delta=0.00025)
    truth = np.interp(t[1:], u, deriv)
    return np.array(
        [
            rms(v[sel]),
            rms(d[sel]),
            rms((v - truth)[sel]),
            rms((v - x["speed"][1:])[sel]),
            rms((d - x["dist"][1:])[sel]),
        ]
    )


def identify():
    for file in sorted((root / "data/q2").glob("b*.npz")):
        for m, t, te, a, x in read(file):
            f = m["freq"]

            def tone(time, y, f=f, t=t):
                ph = 2 * np.pi * f * time
                design = np.stack([np.cos(ph), np.sin(ph), time**0, time, time * time], axis=1)
                valid = t > 0.1
                c = np.linalg.lstsq(design[valid], y[valid], rcond=None)[0]
                return c[0] - 1j * c[1]

            angle = tone(te, a)
            current = tone(t, x["iq"] * 0.001)
            gain = -((2 * np.pi * f) ** 2) * angle / current
            yield {
                "file": file.stem,
                "wheel": m["wheel"],
                "f": f,
                "amp": m["amp"],
                "meas": abs(current),
                "counts": abs(angle) / step,
                "re": gain.real,
                "im": gain.imag,
            }


def screen():
    static = [np.load(root / f"data/q2/still{i}.npz")["e"] for i in range(2)]
    dynamic = [np.load(root / f"data/q2/e{i}.npz")["e"] for i in range(2)]
    grid = [
        (25, 45, 0.5),
        (25, 55, 0.5),
        (25, 65, 0.5),
        (30, 60, 0.5),
        (35, 55, 0.5),
        (35, 65, 0.5),
        (35, 75, 0.5),
        (35, 90, 0.5),
        (45, 75, 0.5),
        (55, 90, 0.5),
        (45, 45, 0.5),
        (55, 55, 0.5),
        (65, 65, 0.5),
        (30, 70, 1),
        (30, 70, 0.25),
        (35, 55, 1),
    ]
    for q, m, v in grid:
        for b in [400, 420, 440, 460, 480] if (q, m) == (35, 55) else [440]:
            params = q, m, v, b
            s = np.mean([replay(x, params) for x in static], axis=0)
            d = np.mean([replay(x, params) for x in dynamic], axis=0)
            yield {
                "quiet": q,
                "moving": m,
                "transition": v,
                "b": b,
                "still_v": s[0],
                "still_d": s[1],
                "moving_v_error": d[2],
                "diff_vs_actual_v": d[3],
                "diff_vs_actual_d": d[4],
                "group_delay_ms": 3000 / (2 * np.pi * m),
                "bw": m * np.sqrt(2 ** (1 / 3) - 1),
            }


if __name__ == "__main__":
    save(root / "b0.csv", list(identify()))
    result = list(screen())
    save(root / "replay.csv", result)
    for x in result:
        if x["b"] == 440:
            print(*[round(v, 5) for v in x.values()][:9])
