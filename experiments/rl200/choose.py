"""仅用选优集挑选权重。尽量保留指令增益和制动能力。"""

import csv
import sys

import numpy as np

from evaluate import test
from rank import summarize
from sim import out


def score(a):
    return (
        a["passed"] * 2
        + a["alive"]
        + a["support"] * 10
        - 5 * abs(a["forward"] - 1)
        - 3 * abs(a["yaw"] - 1)
        + 2 * a["reverse"]
        - 10 * a["drift"]
        - 5 * a["pitch_rms"]
        - 4 * a["jitter"]
        - 0.24 * a["iq2"]
        - 3 * a["brake_m"]
    )


def screen(folder):
    results = []
    # 每四代在 CPU 上重新独立闭环；高迭代上限复验收敛。
    for f in sorted((out / folder).glob("g*.npz")):
        if int(f.stem[1:]) % 4 != 3:
            continue
        for k in ["center", "winner"]:
            name = folder + "_" + f.stem + "_" + k
            (out / name).mkdir(exist_ok=True)
            np.save(out / name / "best.npy", np.load(f)[k])
            test(name, "val", 2)
            results.append(summarize(out / f"val_{name}.csv"))
    print("best", max(results, key=score), flush=True)


if __name__ == "__main__":
    for s in sys.argv[1:]:
        screen(s)
    order = sorted(
        (summarize(f) for f in out.glob("val_*.csv")), key=score, reverse=True
    )
    with open("ranking.csv", "w") as f:
        w = csv.DictWriter(f, fieldnames=order[0], lineterminator="\n")
        w.writeheader()
        w.writerows(order)
