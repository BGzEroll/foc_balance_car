"""统一坐标与物理时间，展示实车复测、未见工况与独立验证曲线。"""

from pathlib import Path

import matplotlib as mpl

mpl.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from stats import get

f = Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf"
if f.exists():
    font_manager.fontManager.addfont(str(f))
plt.rcParams.update(
    {
        "font.family": "Noto Sans CJK SC",
        "font.size": 10,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.spines.left": False,
        "axes.spines.bottom": False,
        "axes.unicode_minus": False,
        "axes.titleweight": "bold",
        "axes.titlelocation": "left",
        "axes.titlepad": 11,
    }
)
colors = {
    "policy555": "#68758a",
    "fit2": "#06796e",
    "lqi": "#d67335",
    "cem1": "#6451bc",
}
names = {"policy555": "555", "fit2": "Fit2", "lqi": "LQI", "cem1": "CEM1"}


def style(ax, x, y):
    ax.set_xlabel(x)
    ax.set_ylabel(y)
    ax.grid(axis="y", color="#dfe4e9")
    ax.set_axisbelow(True)
    ax.tick_params(length=0, pad=5)
    ax.legend(frameon=False, ncol=4, fontsize=9, loc="best")


road = np.load("road.npz")
trace = np.load("traces.npz")
fig, axs = plt.subplots(2, 2, figsize=(13.4, 8.4), layout="constrained")
fig.suptitle(
    "200 Hz 双轮策略   /   固定动作实测与独立仿真", fontsize=18, ha="left", x=0.01
)
for j, key in enumerate(["v", "yr"]):
    ax = axs[0, j]
    ax.set_title(["实车 · 先正后反的纵向指令", "实车 · 同段末尾的纯偏航"][j])
    for i, (name, s) in enumerate(
        [("policy555", "batch2_m_49105"), ("fit2", "batch2_m_29532")]
    ):
        a = road[s].view(np.recarray)
        x = (a.us - a.us[0]) * 1e-6
        if i == 0:
            ax.plot(
                x, a[["forward", "turn"][j]], label="指令", c="#222", ls="--", lw=1.3
            )
        ax.plot(x, a[key], color=colors[name], label=names[name], lw=1.35)
    ax.set_xlim(*[(0.75, 4.78), (4.8, 6.15)][j])
    style(ax, "时间 (s)", ["速度 (m/s)", "偏航角速度 (rad/s)"][j])
ax = axs[1, 0]
ax.set_title("仿真 · 每 250 ms 换向，保留同拍误差")
ax2 = axs[1, 1]
ax2.set_title("仿真 · 旧版强切换的累计纵向误差")
for i, name in enumerate(["lqi", "policy555", "fit2"]):
    a = trace[name + "_reverse"]
    b = trace[name + "_switch"]
    if i == 0:
        ax.plot(a[:, 0], a[:, 1], label="指令", ls="--", c="#222", lw=1.2)
    ax.plot(a[:, 0], a[:, 18], label=names[name], color=colors[name], lw=1.4)
    ax2.plot(
        b[:, 0],
        np.cumsum(abs(b[:, 17] - 0.005 * np.cumsum(b[:, 1]))) * 0.005,
        label=names[name],
        color=colors[name],
    )
ax.set_xlim(0.5, 2.7)
style(ax, "时间 (s)", "速度 (m/s)")
ax2.axvline(8, ls=":", lw=1, c="#999")
style(ax2, "时间 (s)，退出后截断", "绝对路径误差积分 (m·s)")
fig.savefig("result.png", dpi=145)
plt.close(fig)
fig, axs = plt.subplots(1, 3, figsize=(14, 4.2), layout="constrained")
data = get("curves.csv")
for ax, keys, title in zip(
    axs,
    [
        ["cem1", "cem2", "nom1", "nom2", "scale1", "scale2"],
        ["p24_1", "p24_2", "p64_1", "p64_2", "p128_1", "p128_2"],
        ["fit1", "fit2", "fit0", "fp1", "fp2"],
    ],
    ["首轮 CEM · 验证", "不同宽度 PPO · 验证", "实车反馈后 · 新验证目标"],
):
    ax.set_title(title)
    for k in keys:
        q = [x for x in data if x["model"] == k]
        ax.plot(
            [float(r["effective"]) * 1e-6 for r in q],
            [float(r["validation"]) for r in q],
            label=k,
            lw=1.2,
        )
    style(ax, "有效交互 (百万拍)", "验证分数")
    ax.legend(frameon=False, fontsize=8, ncol=2)
fig.savefig("curves.png", dpi=135)
