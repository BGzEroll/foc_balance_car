import numpy as np


def nominal():
    return np.array(
        [
            0,
            0,
            0.68,
            0.95,
            1,
            0.5,
            4,
            0,
            0.18,
            0.075,
            1.2,
            8.15,
            0,
            0.7,
            0,
            0.113,
            5,
            0,
            0,
            0,
            1,
            0,
            0,
            0,
            1,
            0.31831,
            1,
            14,
            14,
            -1.2,
            0,
            0,
            0,
            0,
            0,
            0,
        ],
        dtype="f",
    )


def domain(r, level=0, unseen=False):
    c = nominal()
    if level:
        c[2:12] = r.uniform(
            [0.48, 0.89, 0.93, 0.15, 1.5, -0.022, 0.12, 0.045, -3, 7.48],
            [0.85, 1.05, 1.07, 1, 5.5, 0.022, 0.63, 0.092, 3, 8.22],
        )
        c[15:17] = r.uniform([0.1, 3], [0.125, 10])
        c[19] = r.uniform(0.0001, 0.0005)
        c[21:23] = r.uniform([-0.024, -0.05], [0.014, 0.05])
        c[24] = r.integers(100000)
        c[25:27] = r.uniform([0.25, 0.92], [0.5, 1.09])
        c[27:29] = r.choice([10, 12, 14, 16] if not unseen else [9, 13, 17, 19], 2)
        c[29:34] = r.uniform(
            [-3, 0.002, 0.004, -0.1, 0.04], [3, 0.022, 0.023, 0.1, 0.14]
        )
        if level >= 2:
            c[8] = r.uniform(0.24, 0.85)
            c[19] = r.uniform(0.0002, 0.00085)
            c[30:32] = r.uniform([0.009, 0.012], [0.035, 0.035])
            c[21] = r.uniform(-0.032, 0.015)
            c[22] = r.uniform(-0.08, 0.08)
        if unseen:
            c[4] = r.choice([0.885, 1.105])
            c[26] = r.choice([0.87, 1.14])
    return c


def measured_family(c, r):
    c[8:10] = [r.uniform(0.35, 1.20), r.uniform(0.055, 0.11)]
    c[31] = r.uniform(0.08, 0.24)
    c[34] = r.uniform(1.1, 2.5)
    c[7] *= 0.4
    c[21] *= 0.55
    c[30] = r.uniform(0.004, 0.016)
    return c


def floor_family(c, r):
    c[35] = r.uniform(0.00048, 0.00160)
    c[7] *= 0.35
    c[21] *= 0.5
    c[9] = r.uniform(0.05, 0.104)
    c[31] = r.uniform(0.007, 0.055)
    return c
