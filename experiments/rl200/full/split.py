"""旧 long_switch 的变化因素逐一启用，另测无传输滞后下的快速反拨。"""

import csv
import sys

import numpy as np
from suite import trial

from evaluate import actor, metrics
from sim import out, run


def compare(name):
    rows = []
    for k in ["switch", "reverse", "short"]:
        for j in range(6):
            seed = 811100 + j
            for mode in range(5) if k == "switch" else range(2):
                c, u = trial(k, seed, j)
                if k == "switch":
                    c[18] = mode
                elif mode == 1:
                    c[5:7] = 0
                    c[25] = 0.001
                y = run(c, u, *actor(name))
                m = metrics(y, k, len(u))
                # 第一正相关峰仅解释相位，不替换同拍评分。
                a = y[:, 1]
                b = y[:, 18]
                offsets = np.arange(81) if k != "switch" else [0]
                lag = 5 * np.argmax([np.dot(a[: len(a) - i], b[i:]) for i in offsets])
                rows.append(
                    [
                        name,
                        k,
                        seed,
                        mode,
                        m["alive"],
                        m["passed"],
                        m["duration"],
                        m["v_gain"],
                        m["v_rmse"],
                        m["yaw_rmse"],
                        lag,
                    ]
                )
    with open(out / f"split_{name}.csv", "w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "model",
                "case",
                "seed",
                "mode",
                "alive",
                "passed",
                "duration",
                "gain",
                "v_rmse",
                "yaw_rmse",
                "lag_ms",
            ]
        )
        w.writerows(rows)


if __name__ == "__main__":
    for name in sys.argv[1:]:
        compare(name)
