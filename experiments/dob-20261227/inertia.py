"""同角度、同速度方向的电流差分辨识。只做离线物理核对。"""

import numpy as np
from scipy.integrate import cumulative_trapezoid
from scipy.signal import savgol_filter

from metrics import read, root, save, step


def fit(file, window):
    for m, t, te, a, x in read(file):
        dt = 0.0005
        g = np.arange(0.08, t[-1] - 0.02, dt)
        win = round(window / dt / 2) * 2 + 1
        # 角度和实测 Iq 的两次积分用同一有限窗口最小二乘二次多项式求曲率。
        # 线性项吸收积分初始速度。原始角度没有逐码差分。
        theta = np.interp(g, te, a)
        iq = np.interp(g, t, x["iq"] * 0.001)
        integ = cumulative_trapezoid(cumulative_trapezoid(iq, g, initial=0), g, initial=0)
        rate = savgol_filter(theta, win, 2, deriv=1, delta=dt)
        accel = savgol_filter(theta, win, 2, deriv=2, delta=dt)
        current = savgol_filter(integ, win, 2, deriv=2, delta=dt)
        for k in range(win, len(g) - win, 4):
            if 1 < abs(rate[k]) < 15:
                yield [
                    0 if m["wheel"] == "l" else 1,
                    m["freq"],
                    abs(m["amp"]),
                    theta[k] % (2 * np.pi),
                    rate[k],
                    current[k],
                    accel[k],
                ]


def estimate():
    rows = []
    for win in [0.012, 0.018, 0.024]:
        a = np.array([v for f in (root / "data/q2").glob("b*.npz") for v in fit(f, win)])
        for wheel in (0, 1):
            for f in [0, 20, 32, 40]:
                u = a[(a[:, 0] == wheel) & ((a[:, 1] == f) | (f == 0))]
                for bin_n in (4, 8):
                    xx = xy = pairs = 0
                    key = (u[:, 3] / step / bin_n).astype(int) * 2 + (u[:, 4] > 0)
                    for group in np.unique(key):
                        block = u[key == group]
                        if len(block) < 2:
                            continue
                        i, j = np.triu_indices(len(block), 1)
                        x = block[i, 5] - block[j, 5]
                        y = block[i, 6] - block[j, 6]
                        keep = (abs(x) > 0.4) & (abs(block[i, 4] - block[j, 4]) < 3)
                        xx += x[keep] @ x[keep]
                        xy += x[keep] @ y[keep]
                        pairs += keep.sum()
                    rows.append(
                        {
                            "wheel": wheel,
                            "freq": f,
                            "window": win,
                            "bin_counts": bin_n,
                            "pairs": pairs,
                            "b0": xy / xx if xx else np.nan,
                        }
                    )
    return rows


if __name__ == "__main__":
    rows = estimate()
    save(root / "inertia.csv", rows)
    for x in rows:
        if x["freq"] == 0:
            print(x)
