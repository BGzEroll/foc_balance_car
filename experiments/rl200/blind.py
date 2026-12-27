"""最终保留集。加入独立估计的安装横滚及随起立衰减的有效倾角误差。"""

import csv
import sys

import numpy as np

from evaluate import actor, cases, metrics, scenario
from sim import out, run

for name in sys.argv[1:]:
    rows = []
    for i, case in enumerate(cases):
        for j in range(6):
            seed = 6153130 + 100 * i + j
            c, u = scenario(case, seed)
            rng = np.random.default_rng(3324 + seed)
            c = np.r_[c, [rng.uniform(0.10, 0.12), rng.uniform(3.0, 10.0)]].astype("f")
            if not case.startswith(("ride", "support")):
                c[7] = rng.uniform(-0.035, 0.035)
            y = run(c, u, *actor(name))
            rows.append(
                dict(name=name, case=case, seed=seed, **metrics(y, case, len(u)))
            )
            np.savez_compressed(
                out / f"blind_{name}_{case}_{j}.npz", data=y, settings=c, command=u
            )
    with open("blind_" + name + ".csv", "w") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(
        name, sum(x["passed"] for x in rows), sum(x["alive"] for x in rows), flush=True
    )
