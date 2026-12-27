"""对低附着接管失稳进行独立混合接触课程。固定先验仅有旧纯 RL 权重。"""

import numpy as np

import cem

base = cem.reward
original = cem.scenario


def scenario(r, k, level, n):
    c, u = original(r, k, level, n)
    if k in [0, 1, 5, 6]:
        u[:] = 0
        c[0] = 1.071 if k in [0, 5] else -0.961
        c[1] = 0
        c[2] = r.uniform(0.455, 0.545) if k < 2 else r.uniform(0.57, 0.85)
        c[3] = r.uniform(0.98, 1.09) if k < 2 else r.uniform(0.85, 1.06)
        c[5] = r.uniform(0.2, 1.3)
        c[6] = r.integers(2, 7)
        c[7] = r.uniform(-0.04, 0.04)
    if k == 4:
        u[:] = 0
        u[40 : n // 2, 0] = 0.15
        u[n // 2 : n - 30, 0] = -0.15
    return c, u


def objective(t, n):
    r = base(t, n)
    if abs(t[0, 3]) > 0.8:
        if len(t) < n:
            return -4.0 + len(t) / n
        unstable = abs(t[-60:, 3]).max() > 0.2 or np.ptp(t[:, 17]) > 0.48
        r -= (
            float(unstable) * 4
            + 0.5 * np.ptp(t[:, 17])
            + 0.07 * np.mean(t[:, 13:15] ** 2)
        )
    else:
        for i, j in [(1, 18), (2, 20)]:
            if np.sum(t[:, i] ** 2) > 0.1:
                gain = t[:, i] @ t[:, j] / np.sum(t[:, i] ** 2)
                r -= 1.1 * min((gain - 0.9) ** 2, 1.5)
    return r


if __name__ == "__main__":
    cem.reward = objective
    cem.scenario = scenario
    for seed in [445, 446]:
        cem.train(
            "contact" + str(seed),
            seed,
            parent="ppo_warm",
            gen=25,
            pop=24,
            n=340,
            scale=1.15,
            level=3,
        )
