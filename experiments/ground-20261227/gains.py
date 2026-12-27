"""沿用已有 5 ms 离散对象与积分器，计算纵向 LQI。"""

import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are

plant = json.loads(
    (Path(__file__).resolve().parents[1] / "lqi-20261206/design.json").read_text()
)
a = np.eye(5)
a[:4, :4] = np.array(plant["Ad"])[:4, :4]
a[4, 0] = -0.005
b = np.r_[np.array(plant["Bd"])[:4, 0], 0.0][:, None]
for qv, r in [(160, 0.5), (4, 0.5), (4, 1.5), (16, 2), (16, 4), (4, 4), (4, 8)]:
    p = solve_discrete_are(a, b, np.diag([100, qv, 50, 0.25, 25]), [[r]])
    k = (b.T @ p @ a) / (r + (b.T @ p @ b)[0, 0])
    print(qv, r, "LQI", *(f"{v:.9g}" for v in k[0]))
