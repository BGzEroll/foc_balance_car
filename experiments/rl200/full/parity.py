"""相同八组初态和扰动，比较 GPU 开环回放、闭环和 CPU 独立求解。"""

import sys

import numpy as np

from evaluate import actor, cfg
from sim import motion, out, run

p = actor("policy555")[0]
u = motion()
cmd = np.repeat(u[:, None, :], 8, axis=1)
cmd[:320, -2:] = 0
req = np.zeros_like(cmd)
req[2:8] = 0.3
req[8:14] = -0.3
req[20:] = np.sin(np.arange(len(req) - 20) * 0.27)[:, None, None] * 0.065
for name, x in [("open", req), ("commands", cmd)]:
    np.save(out / (name + ".npy"), x)
if len(sys.argv) == 1:
    sys.exit()
for mode in ["open", "closed"]:
    f = np.load(out / (mode + ".npz"))
    traces = []
    inputs = []
    for i, angle in enumerate([0, 0, 0.03, 0.03, -0.02, -0.02, 1.071, -0.961]):
        c = np.r_[cfg, [0.113, 5.0]].astype("f")
        c[0] = angle
        c[7] = 0.012
        c[12:14] = 0.7, 0.32
        y, x = run(
            c,
            cmd[:, i],
            p if mode == "closed" else req[:, i],
            flags=1 if mode == "closed" else 4,
            observations=True,
        )
        traces.append(y)
        inputs.append(x)
    for n in [5, 40, 200, 1300]:
        m = min([len(t) for t in traces] + [n])
        cpu = np.stack([t[:m] for t in traces], axis=1)
        gpu = f["trace"][:m]
        a = abs(cpu - gpu)
        print(
            mode,
            m,
            "absmax",
            *[round(float(a[:, :, k].max()), 7) for k in [19, 18, 13, 15, 30, 31, 11]],
            round(
                float(
                    abs(np.stack([x[:m] for x in inputs], axis=1) - f["obs"][:m]).max()
                ),
                7,
            ),
            "contacts",
            int(np.sum(cpu[1:, :, 21].sum(1) != f["contacts"][: m - 1])),
            "rms",
            np.mean(cpu[:, :, 18] ** 2) ** 0.5,
            np.mean(gpu[:, :, 18] ** 2) ** 0.5,
        )
