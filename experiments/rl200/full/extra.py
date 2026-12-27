"""看到第一组失败类型后用另一组全新种子检查专项，不参与原盲测。"""

import csv
import sys

from suite import trial

from evaluate import actor, metrics
from sim import out, run

for model in sys.argv[1:]:
    rows = []
    for i, case in enumerate(
        [
            "reverse",
            "short",
            "low",
            "yaw",
            "ride_n",
            "ride_p",
            "still",
            "switch",
            "long",
        ]
    ):
        for j in range(6):
            seed = 414000 + i * 100 + j
            c, u = trial(case, seed, j)
            y = run(c, u, *actor(model))
            m = metrics(y, case, len(u))
            rows.append(
                [
                    model,
                    case,
                    seed,
                    m["alive"],
                    m["passed"],
                    m["duration"],
                    m["v_gain"],
                    m["v_rmse"],
                    m["yaw_rmse"],
                    m["iq2"],
                    m["numerical"],
                ]
            )
    with open(out / f"post_{model}.csv", "w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "model",
                "case",
                "seed",
                "alive",
                "passed",
                "duration",
                "gain",
                "v_rmse",
                "yaw_rmse",
                "iq2",
                "numerical",
            ]
        )
        w.writerows(rows)
    print(model, flush=True)
