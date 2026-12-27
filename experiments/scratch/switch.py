"""旧时间与修复后同种子重放，保留历史验收口径。"""

import csv
import sys

from evaluate import actor, metrics
from sim import out, run
from suite import trial

label, name = sys.argv[1:3]
rows = []
for base in [9559000, 811100, 414700]:
    for mode in (
        range(5) if base == 811100 and name in ["lqi", "policy555", "fit2"] else [1]
    ):
        for j in range(6):
            c, u = trial("switch", base + j, j)
            c[18] = mode
            y = run(c, u, *actor(name))
            m = metrics(y, "switch", len(u))
            rows.append(
                [
                    label,
                    name,
                    base + j,
                    mode,
                    *[
                        m[k]
                        for k in [
                            "alive",
                            "passed",
                            "duration",
                            "v_gain",
                            "yaw_gain",
                            "v_rmse",
                            "yaw_rmse",
                            "iq2",
                            "numerical",
                        ]
                    ],
                ]
            )
with open(out / f"{name}.csv", "w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        "variant name seed mode alive passed duration gain yaw v_rmse yaw_rmse iq2 numerical".split()
    )
    w.writerows(rows)
print(label, name, sum(x[4] for x in rows if x[3] == 1), flush=True)
