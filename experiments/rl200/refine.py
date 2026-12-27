"""强化有符号增益并考察俯仰、制动、实际电流和低附着。"""

import numpy as np

import cem

base = cem.reward


def objective(t, n):
    cmd = t[:, 1]
    turn = t[:, 2]
    v = t[:, 18]
    w = t[:, 20]

    def tracking(u, y):
        power = u @ u
        if not power:
            return 0.0
        gain = y @ u / power
        # 独立评价跟踪方向和能量，短周期中不鼓励大幅反相。
        return min(2, (gain - 1) ** 2) * 0.95 + max(0, -gain) * 0.55

    cost = tracking(cmd, v) + 0.6 * tracking(turn, w)
    cost += 0.65 * np.tanh(np.mean(v[-50:] ** 2) / 0.005) + 0.5 * np.tanh(
        np.mean(t[-50:, 19] ** 2) / 0.003
    )
    cost += 0.14 * np.mean(np.sum(t[:, 13:15] ** 2, axis=1))
    cost += 0.12 * np.tanh((t[-1, 17] - 0.005 * cmd.sum()) ** 2 / 0.01)
    return base(t, n) - cost


old = cem.scenario


def scenario(r, k, level, n):
    c, u = old(r, k, level, n)
    if k in (5, 6):
        u[:] = 0
    if k == 4:
        period = r.uniform(0.45, 1.05)
        u[:, 0] = np.sign(
            np.sin(np.arange(n) * 0.005 * 2 * np.pi / period)
        ) * r.uniform(0.09, 0.16)
        u[-60:, 0] = 0
    if k == 1:
        c[0] *= 0.28
        c[12] = 0
        u[30 : int(n * 0.67), 0] = r.choice([-1, 1]) * 0.067
    if k in (1, 3) and r.random() < 0.5:
        c[5:7] = [1.5, 6]
    return c, u


if __name__ == "__main__":
    cem.reward = objective
    cem.scenario = scenario
    for seed in [224, 225]:
        cem.train(
            "refine" + str(seed),
            seed,
            parent="r15",
            scale=0.62,
            gen=22,
            pop=22,
            n=510,
            level=3,
        )
