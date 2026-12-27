"""从归档实测记录画同轴曲线，标记首次零速、严格稳定区间和再起动。"""

import matplotlib

matplotlib.use("Agg")
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

from report import folder, read

font = Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf"
if font.exists():
    font_manager.fontManager.addfont(font)
plt.rcParams.update(
    {
        "font.family": ["Noto Sans CJK SC", "DejaVu Sans"],
        "axes.grid": True,
        "grid.alpha": 0.19,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.titlelocation": "left",
        "axes.unicode_minus": False,
        "font.size": 10,
    }
)
colors = ["#ba4d30", "#007a7e"]
data = np.load(folder / "road.npz")
rows = read("ground")
fig, axes = plt.subplots(3, 2, figsize=(12.8, 8), layout="constrained", sharex=True)
for col, (old, new, title) in enumerate(
    [
        (31286, 18393, "左行  ·  基线回退最远的一次"),
        (35449, 26366, "右行  ·  基线回退居中的一次"),
    ]
):
    axes[0, col].set_title(title)
    for n, tag, color in [(old, "基线", colors[0]), (new, "候选 C", colors[1])]:
        row = next(a for a in rows if int(a["seq"]) == n and a["n"] == "1000")
        a = data[row["batch"] + "_" + str(n)].view(np.recarray)
        i = np.flatnonzero(a.seq == n + 220)[0]
        t = (a.us.astype(float) - a.us[i]) / 1e6
        sign = float(row["sign"])
        x = 1000 * sign * (a.x - a.x[i])
        v = sign * a.v
        axes[0, col].plot(t, v, c=color, label=f"{tag}  #{n}", lw=1.4)
        axes[1, col].plot(t, x, c=color, lw=1.6)
        axes[2, col].plot(t, (a.ul + a.ur) * 0.5 * sign, c=color, lw=1, alpha=0.83)
        z = float(row["zero"])
        stable = float(row["strict"])
        end = stable + float(row["held"])
        axes[0, col].scatter([z], [0], marker="o", s=28, color=color, zorder=4)
        axes[1, col].scatter(
            [stable], [np.interp(stable, t, x)], marker="s", s=36, color=color, zorder=4
        )
        axes[1, col].axvspan(stable, end, color=color, alpha=0.08)
        if float(row["restart"]):
            axes[1, col].scatter(
                [end], [np.interp(end, t, x)], marker="x", s=55, color=color, zorder=5
            )
    axes[0, col].legend(frameon=False, loc="upper right")
    for ax in axes[:, col]:
        ax.axvline(0, c="#475569", ls="--", lw=1)
        ax.set_xlim(-0.48, 5)
    axes[2, col].set_xlabel("相对 MCU 收到零指令的时间  s")
for ax, label in zip(
    axes[:, 0], ["沿行驶方向速度  m/s", "相对松杆点里程  mm", "同向共模请求  A"]
):
    ax.set_ylabel(label)
fig.suptitle(
    "同指令实车配对   |   虚线为松杆，圆点为首次零速，方块和阴影为持续稳定，叉号为再起动",
    fontsize=13,
)
fig.savefig(folder / "road.png", dpi=128)
fig, ax = plt.subplots(2, 2, figsize=(12, 5.8), layout="constrained")
for i, key in enumerate(["unload", "regrip"]):
    for label, color in zip(["基线", "候选 C"], colors):
        t = np.load(folder / "forces.npz")[key + str(colors.index(color))]
        time = t[:, 0] - 1.7
        ax[0, i].plot(time, (t[:, 17] - t[340, 17]) * 1000, color=color, label=label)
        ax[1, i].plot(time, t[:, 18], color=color, lw=1.2)
    for axis in ax[:, i]:
        axis.axvline(0, c="#475569", ls="--")
        for s in [0.25, 3.3] if i == 0 else [0.25, 2.0, 3.85]:
            axis.axvline(s, c="#916814", ls=":")
        axis.set_xlim(-0.4, 6)
    ax[0, i].set_title(
        ["+0.12 N 加载，3.3 s 卸力", "反向牵引，2 s 卸力，3.85 s 重新加载"][i]
    )
    ax[1, i].set_xlabel("相对松杆的时间  s")
ax[0, 0].set_ylabel("车体路径偏移  mm")
ax[1, 0].set_ylabel("速度  m/s")
ax[0, 1].legend(frameon=False)
fig.suptitle("仿真单例  ·  虚线为松杆，点线为载荷变更。两条曲线使用相同初态和负载。")
fig.savefig(folder / "forces.png", dpi=128)
