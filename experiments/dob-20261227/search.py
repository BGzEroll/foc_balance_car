"""分阶段收敛，保留速度、突跳、换向与电流各分项。"""

import sys
from pathlib import Path

import numpy as np

from metrics import analyze, root
from series import config, trial


def rank(c, s, p, r):
    names = list({(z["k"], z["limit"], z["quiet"], z["moving"], z["transition"], z["b"]) for z in s})
    rows = []
    for name in names:

        def take(data, col, default=0, name=name):
            vals = [
                z[col]
                for z in data
                if tuple(z[j] for j in ("k", "limit", "quiet", "moving", "transition", "b")) == name
            ]
            return np.nanmean(vals) if vals else default

        v, dist, stall, amps = take(s, "v50"), take(s, "traj"), take(s, "stall"), take(s, "iq")
        jump, rev, start = take(p, "jump"), take(r, "overshoot"), take(p, "success")
        # 保持各指标权重不变，缺失整组的指标仅用于同阶段比较。
        score = v + 4 * dist + 0.25 * stall + 0.15 * amps + 0.95 * jump + 0.04 * rev - 0.05 * start
        rows.append([round(score, 6), *name, v, dist, stall, amps, jump, rev, start, take(s, "sat")])
    return sorted(rows)


def limits(gains):
    for j, limit in enumerate([0.20, 0.12, 0.08, 0.27, 0.16]):
        for k in gains[:: 1 if j % 2 == 0 else -1]:
            key = f"g{k}_{int(limit * 100)}"
            yield config(k, limit)
            yield trial(key + "v", 4, 0.5, -0.5, 1, 2750, 30)
            yield trial(key + "r", 5, -0.6, 0.6, 1, 2150, 25)
            yield trial(key + "p", 6, -0.9, 0.9, 1, 4800, 50)


if __name__ == "__main__":
    src = sys.argv[1]
    paths = sorted((root / "data" / src).glob("*.npz"))
    if src == "q2":
        paths = [p for p in paths if p.stem[0] in "psrzmx" and p.stem[1:].isdigit()]
    scores = rank(*analyze(paths))
    np.savetxt(
        root / (src + "-ranking.csv"),
        scores,
        fmt="%.6g",
        delimiter=",",
        header="score,k,limit,static,moving,switch,b0,v50,traj,stall,iq,jump,reverse_peak,start,sat",
        comments="",
    )
    print(np.round(scores, 4))
    if len(sys.argv) > 2:
        gains = [round(row[1] * 100) for row in scores[:2]]
        Path(sys.argv[2]).write_text("\n".join(limits(gains)) + "\n")
