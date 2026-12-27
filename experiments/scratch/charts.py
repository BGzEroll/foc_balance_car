"""只读归档，绘制有时间和单位的代表性对照。"""

from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

from tables import dest, load, np

font = Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf"
if font.exists():
    font_manager.fontManager.addfont(font)
plt.rcParams.update(
    {
        "font.family": ["Noto Sans CJK SC", "DejaVu Sans"],
        "font.size": 10,
        "axes.spines.right": False,
        "axes.spines.top": False,
        "axes.grid": True,
        "grid.alpha": 0.18,
        "axes.titlelocation": "left",
        "axes.titleweight": "bold",
        "axes.labelcolor": "#394c62",
        "text.color": "#182c42",
    }
)
colors = ["#334155", "#b66e1c", "#c04353", "#037e80"]
labels = ["LQI", "第一代", "第二代", "第三代"]
real = np.load(dest / "real.npz")


def save(fig, name):
    fig.savefig(dest / (name + ".png"), dpi=155, bbox_inches="tight", facecolor="white")
    plt.close(fig)


fig, ax = plt.subplots(2, 2, figsize=(11, 6.7), layout="constrained")
for key, label, color in zip(["lqi", "fresh1", "fresh2", "fresh3"], labels, colors):
    for a, c, k, title, unit in [
        (ax[0, 0], "w0", "v", "直行  +65 mm/s", "车速  mm/s"),
        (ax[0, 1], "w4", "yr", "复合  +78 mm/s 与 +0.34 rad/s", "偏航角速度  rad/s"),
        (ax[1, 0], "p2", "x", "双轮共模  +0.32 A，90 ms", "相对里程  mm"),
        (ax[1, 1], "k2", "v", "低速  +28 mm/s", "车速  mm/s"),
    ]:
        if key + "_" + c not in real:
            continue
        y = real[key + "_" + c].view(np.recarray)
        t = (y.us.astype(float) - y.us[40]) / 1e6
        end = np.flatnonzero((y.forward != 0) | (y.pl != 0))[-1] + 1
        z = y[k] if k == "yr" else (y.x - y.x[40]) * 1000 if k == "x" else y.v * 1000
        a.plot(t, z, color=color, label=label, lw=1.3)
        if len(a.lines) == 1:
            if k != "x":
                a.plot(
                    t,
                    y.turn if k == "yr" else y.forward * 1000,
                    "--",
                    c="#8696ae",
                    lw=1.1,
                    label="指令",
                )
            a.axvspan(0, t[end], color="#91b7c5", alpha=0.13)
            a.set(title=title, ylabel=unit, xlabel="相对时间  s")
ax[0, 0].legend(ncol=3, frameon=False, fontsize=9)
fig.suptitle(
    "实车单次记录  ·  阴影为激励时段，撤销后继续闭环 2 秒",
    fontweight="bold",
    fontsize=14,
)
save(fig, "road")
fig, ax = plt.subplots(2, 2, figsize=(11, 6.5), layout="constrained")
for i, name in enumerate(["lqi", "first", "s3final", "holdfinal"]):
    d = load("crawl")
    d = d[d.model == name]
    s = load("response")
    s = s[s.model == name]
    for a, x, y, title, unit in [
        (ax[0, 0], d.speed, d.success, "连续运动通过数", "通过数 / 6"),
        (ax[0, 1], d.speed, d.ripple * 1000, "末 1.75 秒速度标准差", "mm/s"),
    ]:
        a.plot(x, y, ".-", color=colors[i], label=labels[i])
        a.set(title=title, ylabel=unit, xlabel="目标速度  m/s", xscale="log")
    for k, a in enumerate(ax[1]):
        t = s[s.axis == k]
        a.plot(t.hz, t.mag, ".-", color=colors[i])
        a.set(title=["纵向增益", "偏航增益"][k], ylabel="幅值比", xlabel="频率  Hz")
ax[0, 0].legend(frameon=False, ncol=2)
fig.suptitle("独立 CPU 复验  ·  低纹波也可能来自拒动", fontweight="bold", fontsize=14)
save(fig, "sim")
z = load("learning")
fig, ax = plt.subplots(1, 2, figsize=(10, 3), layout="constrained")
for a, jobs, title in zip(
    ax,
    [["rg1", "rg2"], ["s3pol", "s3nom", "holdnet"]],
    ["随机根  ·  初轮 PPO", "滚阻修正后  ·  不同初值或任务分布"],
):
    for i, key in enumerate(jobs):
        y = z[z.job == key]
        a.plot(y.steps / 1e6, y.reward_s, label=key, color=colors[i + 1])
    a.legend(frameon=False)
    a.set(title=title, xlabel="本作业有效交互  百万步", ylabel="每秒平均回报")
save(fig, "learning")
