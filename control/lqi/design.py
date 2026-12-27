"""用标称机械参数计算电流输入的两组离散 LQI 增益。"""

import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete


def models(p):
    """纵向输入为 Iq 左右和，偏航输入为右减左，单位 A。"""
    m = p["body_mass"]
    r = p["wheel_radius"]
    h = np.hypot(p["com_height"], p["com_forward"])
    mass = m + 2 * p["wheel_mass"] + 2 * p["wheel_inertia"] / r**2
    inertia = np.array([[mass, m * h], [m * h, p["pitch_inertia"] + m * h**2]])
    gravity = np.linalg.solve(inertia, [0, m * p["gravity"] * h])
    current = np.linalg.solve(inertia, [1 / r, -1]) * p["Kt"]
    a = np.zeros((4, 4))
    a[0, 1] = a[2, 3] = 1
    a[[1, 3], 2] = gravity
    b = np.zeros((4, 1))
    b[[1, 3], 0] = current
    yaw_gain = p["track"] * p["Kt"] / (2 * r * p["yaw_inertia"])
    return (a, b), (np.array([[0, 1], [0, 0]]), np.array([[0], [yaw_gain]]))


def design(model, weights, dt):
    """物理对象零阶保持离散化，位置或航向误差在控制输出后前向积分。"""
    a, b = model
    n = len(a)
    c = np.eye(1, n)
    ad, bd, *_ = cont2discrete((a, b, c, 0), dt)
    aug = np.eye(n + 1)
    aug[:n, :n] = ad
    aug[n, :n] = -dt * c[0]
    u = np.vstack((bd, [[0.0]]))
    r = np.array([[weights["r"]]])
    p = solve_discrete_are(aug, u, np.diag(weights["q"]), r)
    return np.linalg.solve(r + u.T @ p @ u, u.T @ p @ aug)[0]


if __name__ == "__main__":
    plant = json.loads(Path(__file__).with_name("plant.json").read_text())
    longitudinal, yaw = models(plant["parameters"])
    for name, model, key in [
        ("common", longitudinal, "longitudinal"),
        ("differential", yaw, "yaw"),
    ]:
        gain = design(model, plant[key], plant["sample_s"])
        print(name, ", ".join(f"{v:.9g}f" for v in gain))
