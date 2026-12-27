"""从归档中的实车时序复算同侧起立和回中曲线，保留松杆后的反向运动。"""

from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

font = Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf"
if font.exists():
    font_manager.fontManager.addfont(font)
plt.rcParams.update(
    {
        "font.family": ["Noto Sans CJK SC", "DejaVu Sans"],
        "axes.grid": True,
        "grid.alpha": 0.2,
        "axes.spines.right": False,
        "axes.spines.top": False,
        "axes.titlelocation": "left",
        "font.size": 10,
    }
)
d = Path("results/brake")
data = np.load(d / "records.npz")
fig, axes = plt.subplots(2, 2, figsize=(11, 6), layout="constrained")
for label, tags, color in [
    ("第三代", ["fresh3"], "#ad523b"),
    ("续训版", ["brake3", "brake6"], "#006f77"),
]:
    traces = [
        data[key].view(np.recarray)
        for key in data
        if key.split("_")[0] in tags and "_rise_" in key and data[key]["pitch"][0] > 0
    ]
    for j, t in enumerate(traces):
        x = (t.us.astype(float) - t.us[0]) * 1e-6
        for ax, y in zip(axes[0], [t.pitch * 180 / np.pi, t.rate]):
            ax.plot(
                x,
                y,
                label=label if j == 0 else None,
                color=color,
                alpha=1 if j == 0 else 0.6,
                lw=1.6,
            )
            ax.set(xlim=(0, 1.6), xlabel="起立后时间  s")
    stops = [
        data[key].view(np.recarray)
        for key in data
        if key.split("_")[0] in tags and "_stop_" in key
    ]
    for ax, raw in zip(
        axes[1], [[-t.v for t in stops], [-1000 * (t.x - t.x[220]) for t in stops]]
    ):
        time = (np.arange(540) - 220) * 0.005
        q = np.percentile(raw, [25, 50, 75], axis=0)
        ax.fill_between(time, q[0], q[2], color=color, alpha=0.14)
        ax.plot(time, q[1], color=color, lw=1.6, label=label + f"  n={len(raw)}")
        ax.set(xlabel="相对松杆时间  s")
axes[0, 0].set(title="正支撑起立  ·  俯仰角", ylabel="角度  °")
axes[0, 1].set(title="起立冲击  ·  俯仰角速度", ylabel="rad/s")
axes[1, 0].set(title="后退 0.15 m/s  ·  沿原方向速度", ylabel="m/s")
axes[1, 1].set(
    title="松杆后里程偏移  ·  回摆仍然存在",
    ylabel="mm",
    xlim=(-0.1, 1.6),
    ylim=(-38, 80),
)
axes[1, 0].plot(time, 0.15 * (time < 0), "--", color="#546276", label="指令")
for a in axes[1]:
    a.axvline(0, ls=":", color="#607184")
for a in axes[:, 0]:
    a.legend(frameon=False)
fig.suptitle("实车复测  |  上排为各次起立，下排为逐拍中位数和四分位区间", fontsize=13)
fig.savefig(d / "compare.png", dpi=125)
