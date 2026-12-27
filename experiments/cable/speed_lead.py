"""按实测短脉冲和难停车样本，搜索新输入投影。"""

import sys
from dataclasses import replace
from multiprocessing import Pool

from engine import model, np, out, run, status
from evaluation import paths
from metrics import write


def point(args):
    i, t, g, k, encoding, folder = args
    p, cfg = model("slope/g000.npy")
    p += t * (model("fine/best.npy")[0] - p)
    w = np.zeros((130, 28), "f")
    w[:, :26] = p[:3380].reshape(130, 26)
    w[0, 26:] = [-g, g]
    w[0, 24] += k
    if encoding == 13:
        root = model("catch/g008.npy")[0]
        frozen = [j for j in range(22) if j not in (9, 11)]
        w[:, frozen] = root[:2860].reshape(130, 22)[:, frozen]
        p[3380:] = root[2860:]
    cfg = replace(cfg, dim=28, encoding=encoding)
    p = np.r_[w.ravel(), p[3380:]]
    d = out / folder
    name = f"g{i:03}.npy"
    np.save(d / name, p)
    return {"name": name, "t": t, "g": g, "k": k, **screen(p, cfg)}


def screen(p, cfg):
    stat = []
    for j in (16, 21, 29, 0, 4, 12, 18, 25, 31):
        for label, c, u, end in paths(j, 902850, True):
            if label not in (
                "negative",
                "positive",
                "unload",
                "rope",
                "free",
                "cross",
                "switch",
            ):
                continue
            if label in ("cross", "switch"):
                y = run(p, c, u, cfg)[0]
                if status(y, len(u)) != "time":
                    stat.append([10, 1, 1, 1, 1])
                continue
            n = end + 600
            y = run(p, c, u[:n], cfg)[0]
            if status(y, n) != "time":
                stat.append([10, 1, 1, 1, 1])
                continue
            m = np.flatnonzero(y[end:, 30] >= 10)
            x = (-1) ** j * (y[end:, 17] - y[end, 17])
            stat.append(
                [
                    m[0] * 0.005 if len(m) else 3,
                    x.max() - x[x.argmax() :].min(),
                    abs(y[end + 520 : end + 600, 18]).mean(),
                    y[:end, 18] @ u[:end, 0] / (u[:end, 0] @ u[:end, 0]),
                    abs(y[end, 18]),
                ]
            )
    a = np.array(stat)
    return {
        "anchor": a[:, 0].max(),
        "back": a[:, 1].max(),
        "tail": a[:, 2].max(),
        "gain": a[:, 3].mean(),
        "v0": a[:, 4].mean(),
    }


if __name__ == "__main__":
    encoding = int(sys.argv[1])
    folder = {9: "lead", 10: "slow", 11: "mid", 12: "motion", 13: "touch"}[encoding]
    d = out / folder
    d.mkdir(exist_ok=True)
    replace(model("slope/g000.npy")[1], dim=28, encoding=encoding).save(d)
    with Pool(8) as pool:
        scores = pool.map(
            point,
            [
                (k * 9 + j, t, g, b, encoding, folder)
                for k, (t, b) in enumerate(
                    [(0, 0.012), (0.32, 0), (0.60, -0.012), (0.80, -0.022)]
                )
                for j, g in enumerate(
                    [0.03, 0.055, 0.08, 0.105, 0.13, 0.155, 0.18, 0.205, 0.23]
                )
            ],
            chunksize=1,
        )
    write(d / "cost.csv", scores)
    for r in scores:
        print(r["name"], *np.round(list(r.values())[1:], 4))
