"""驱动和负载分开采样。数组中的力和时钟仅供物理引擎。"""

import numpy as np
from joystick import gesture, styles
from objects import domain, floor_family


def scene(seed, k, n, rev=0, unseen=False):
    r = np.random.default_rng(seed)
    c = np.r_[floor_family(domain(r, 1, unseen), r), r.uniform(-0.0008, 0.0008)].astype(
        "f"
    )
    c[6] = r.choice([3, 4, 4, 5, 5, 6])
    c[5] = r.uniform(0.23, 1.24)
    c[11] = r.uniform(7.72, 8.22)
    c[21] = r.uniform(-0.019, 0.019)
    c[22] *= 0.55
    c[0] = r.uniform(-0.04, 0.04)
    if k % 12 < 2:
        c[0] = 1.071 if k % 12 == 0 else -0.961
        c[2] = r.uniform(0.55, 0.8)
    a = np.zeros((n, 17), "f")
    sign = r.choice([-1, 1])
    start = 280 if k % 12 < 2 else 65
    if k % 12 in (0, 1, 2, 3, 4, 5, 6, 7):
        if k % 12 in (0, 1) and n < 900:
            return c, a
        amp = (
            r.choice([0.045, 0.09, 0.13, 0.15, 0.23, 0.36, 0.48, 0.6])
            if k % 12 != 3
            else r.uniform(0.01, 0.055)
        )
        end = start + int(r.integers(76, min(n - 290 - start, 318)))
        w = r.uniform(0.26, 2.094) * r.choice([-1, 1]) if k % 12 in (4, 5) else 0
        if k % 12 == 5 and r.random() < 0.4:
            amp = 0
        a[start:end, :2] = [sign * amp, w]
        if k % 12 == 6:
            a[end : end + 108, 0] = -sign * amp
        if k % 12 == 7:
            a[end - 47 : end, 0] *= np.linspace(1, 0.03, 47)
        if rev and k % 12 in (2, 4, 6, 7):
            # 复现现场短点动和控件松手时序，命令不再延长。
            a[:] = 0
            speed = r.choice([0.075, 0.11, 0.15, 0.18, 0.24])
            length = int(r.choice([92, 120, 160, 220]))
            a[100 : 100 + length, 0] = sign * speed
            if k % 12 == 4:
                a[110 : 100 + length, 1] = sign * 0.42
    else:
        a[:, :7] = gesture(r, styles[(k // 12 * 4 + k % 12 - 8) % len(styles)], n)
    if rev == 3 and k % 12 in (2, 3, 4, 5, 6, 7):
        a[:] = 0
        amp = r.choice([0.01, 0.02, 0.028, 0.04, 0.052, 0.075, 0.10, 0.15])
        a[90:430, 0] = amp * sign
        a[720:1000, 0] = -amp * sign
        if k % 12 == 4:
            a[200:390, 1] = 0.38
        a[:, 12] = r.uniform(0.027, 0.06)
        a[50:850, 6] = r.uniform(-0.1, 0.1)
        return c, a
    if rev == 2 and k % 12 in (2, 3, 4, 6, 7):
        # 回放 A、B 的相反方向、低速拉扯和短指令，独立选择卸力时刻。
        a[:] = 0
        amp = r.choice([0.065, 0.10, 0.15, 0.15, 0.18, 0.25])
        t = int(r.choice([120, 220, 270]))
        a[100 : 100 + t, 0] = sign * amp
        if k % 12 == 4:
            a[124 : 100 + t - 20, 1] = sign * 0.38
        start = r.choice([0, 60, 100 + t, 200 + t, 460])
        a[start : r.choice([n, n - 240, n - 420]), 6] = r.choice([-1, 1]) * r.uniform(
            0.055, 0.13
        )
        a[:, 12] = r.uniform(0.028, 0.082)
        a[:, 13] = r.uniform(-0.026, 0.026)
        return c, a
    load = int(r.integers(0, 9))
    if load <= 1:
        return c, a
    phi = r.uniform(-np.pi, np.pi)
    if load % 2:
        phi = r.uniform(-0.4, 0.4) + r.choice([0, np.pi])
    axis = np.array([np.cos(phi), np.sin(phi)])
    a[:, 12] = r.uniform(0.016, 0.094)
    a[:, 13] = r.uniform(-0.035, 0.035)
    t = r.integers(start, min(n - 96, start + 540))
    end = r.integers(t + 60, n)
    if load in (2, 3, 4):
        a[:, 7:9] = axis
        a[:, 9] = r.uniform(-0.075, 0.18)
        a[:, 10] = r.uniform(0.38, 1.72)
        a[:, 11] = r.uniform(0.0, 0.16)
        a[:, 14] = r.uniform(0.045, 0.155)
        if load == 3:
            a[:t, 9] += 1.2
        if load == 4:
            a[end:, 14] = 0
    else:
        value = r.uniform(0.03, 0.14)
        if rev:
            value *= 1.18
        force = np.ones(n)
        if load == 5:
            force[:t] = 0
        if load == 6:
            force[end:] = 0
        if load == 7:
            force = np.sin(np.arange(n) * r.uniform(0.001, 0.012) + phi)
        if load == 8:
            force[:t] = -1
            force[end:] = 0
            force[t : t + 14] += r.uniform(3, 7)
        a[:, [6, 15]] = force[:, None] * axis * value
    return c, a
