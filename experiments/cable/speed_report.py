"""独立读取速度实验归档。无需串口和仿真环境。"""

import csv
import gzip
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import numpy as np
from matplotlib import font_manager
from matplotlib import pyplot as plt

folder = Path(__file__).parent / "results/speed"
font = Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf"
if font.exists():
    font_manager.fontManager.addfont(font)
plt.rcParams.update(
    {
        "font.family": ["Noto Sans CJK SC", "DejaVu Sans"],
        "font.size": 10,
        "axes.unicode_minus": False,
        "axes.grid": True,
        "grid.alpha": 0.19,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.titlelocation": "left",
    }
)


def load(name):
    with gzip.open(folder / (name + ".csv.gz"), "rt") as f:
        return list(csv.DictReader(f))


def col(rows, k):
    return np.array([float(r[k]) for r in rows])


a = load("speed_hold")
pad = load("holdout")
park = load("more_park")
match = load("final_match") + load("touch_match")
with (folder / "ground.csv").open() as f:
    road = list(csv.DictReader(f))
records = np.load(folder / "road.npz")
fig, axes = plt.subplots(2, 2, figsize=(12, 7.8), layout="constrained")
ax, err, low, brake = axes.flat
ax.plot([0, 0.6], [0, 0.6], "--", color=".48", lw=1.2, label="理想")
err.axhline(0, color=".45", lw=1)
low.axhline(0.04, ls="--", color=".5", lw=1.2)


def pick(k):
    return [q for q in match if q["name"] == k and q["test"] == "match"]


models = ["catch/g008.npy", "touch/g004.npy"]
base, alt = map(pick, models)
assert [(r["j"], r["target"]) for r in base] == [(r["j"], r["target"]) for r in alt]
paired = abs(col(base, "v0") - col(alt, "v0")) <= 0.005
for i, (tag, name, color) in enumerate(zip(models, "CT", ["#ad502b", "#007b78"])):
    z = [q for q in a if q["model"] == tag and float(q["force"]) == 0]
    u, v = col(z, "target"), col(z, "mean")
    x = np.unique(abs(u))
    level = np.unique(u)
    vals = np.array([v[abs(u) == j] * np.sign(u[abs(u) == j]) for j in x])
    mid = np.median(vals, axis=1)
    signed = np.array([np.median(v[u == j]) for j in level])
    slope = signed @ level / (level @ level)
    diff = signed - level * slope
    print(
        name,
        "稳态 MAE / P90 / 过原点斜率 / 非线性 RMS",
        np.round(
            [
                abs(col(z, "error")).mean(),
                np.percentile(abs(col(z, "error")), 90),
                slope,
                np.mean(diff**2) ** 0.5,
            ],
            6,
        ),
    )
    print(
        "正向满杆 10/50/90",
        np.percentile(v[u == 0.6], [10, 50, 90]),
        "实际峰值",
        np.percentile(col(z, "hold_peak")[u == 0.6], [50, 100]),
    )
    print("档位中位", np.round(mid, 4))
    ax.plot(x, mid, "o-", ms=4, color=color, label=name)
    err.plot(x, (mid - x) * 1000, "o-", ms=4, color=color, label=name)
    lo, hi = np.percentile(vals, [10, 90], axis=1)
    err.fill_between(x, (lo - x) * 1000, (hi - x) * 1000, color=color, alpha=0.14)
    b = [r for r in park if r["model"] == tag]
    print(
        "驻停",
        *[np.isfinite(col(b, "strict_" + n)).sum() for n in ("600", "1000")],
        np.round(np.percentile(col(b, "back_1000"), [50, 90, 99, 100]), 5),
    )
    h = [q for q in pad if q["model"] == tag]
    print("完整手柄", sum(r["status"] == "time" for r in h), len(h))
    pairs = [q for q, ok in zip(pick(tag), paired) if ok]
    x = np.unique(abs(col(pairs, "target")))
    med = []
    for k in x:
        s = [q for q in pairs if abs(float(q["target"])) == k]
        med.append(1000 * np.median(col(s, "brake")))
        print(
            "等初速",
            k,
            len(s),
            round(med[-1], 2),
            round(np.median(col(s, "strict")), 3),
        )
    brake.bar(
        np.arange(len(x)) + (i - 0.5) * 0.35, med, width=0.34, color=color, label=name
    )
    brake.set_xticks(np.arange(len(x)), [f"{k:.2f}" for k in x])
    cases = [
        q
        for q in road
        if q["batch"] == "speed" + name
        and q["n"] == "1000"
        and q["status"] == "ok"
        and q["key"] in "ABFJLROS"
    ]
    for k in "ABFJLROS":
        lines = [r for r in cases if r["key"] == k]
        print(
            name,
            k,
            len(lines),
            np.round(
                [
                    np.median(col(lines, key))
                    for key in ["last05", "gain", "v0", "brake", "back", "strict"]
                ],
                4,
            ),
        )
    for j, q in enumerate(r for r in cases if r["key"] in "AB"):
        y = records[f"speed{name}_{q['seq']}"]
        t = (y["seq"].astype(float) - float(q["seq"])) * 0.005
        # 50 ms 块均值显示车速，统计数据使用原始采样。
        v = y["v"][(t >= 0) & (t < 4)].reshape(-1, 10).mean(1)
        low.plot(
            np.arange(len(v)) * 0.05 + 0.0225,
            float(q["sign"]) * v,
            color=color,
            alpha=0.72,
            lw=1.4,
            label=name if j == 0 else None,
        )
ax.set(
    title="仿真 · 持续推杆 10 s，末 3 s 双向中位数",
    xlabel="纵向请求幅值 (m/s)",
    ylabel="沿请求方向速度 (m/s)",
)
err.set(
    title="仿真 · 分档稳态误差，阴影为 P10–P90",
    xlabel="纵向请求幅值 (m/s)",
    ylabel="实际 − 请求 (mm/s)",
)
low.axvline(2.8, ls=":", color=".3")
low.set(
    title="有线实车 · ±0.04 m/s，2.8 s 回中，全部完整试次",
    xlabel="推杆后时间 (s)",
    ylabel="沿请求方向速度 (m/s)",
)
brake.set(
    title="仿真 · 同入刹速度配对，5 s 内中位刹距",
    xlabel="入刹速度档 (m/s)",
    ylabel="最大前冲 (mm)",
)
for a in axes.flat:
    a.legend(frameon=False, ncol=3)
fig.savefig(folder / "speed.png", dpi=160)
