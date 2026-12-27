"""绘制第二次纯策略全过程的原始记录，以及同一仿真种子的快反拨失败。"""

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager

from fields import SPEED

font = Path.home() / ".local/share/fonts/NotoSansCJKsc-Regular.otf"
if font.exists():
    font_manager.fontManager.addfont(str(font))

plt.rcParams.update(
    {
        "font.family": "Noto Sans CJK SC",
        "font.size": 10,
        "axes.spines.right": False,
        "axes.spines.top": False,
        "axes.spines.left": False,
        "axes.spines.bottom": False,
        "axes.unicode_minus": False,
    }
)
a = np.load("board.npz")["actor555_2"].view(np.recarray)
t = (a.us.astype(float) - a.us[0]) * 1e-6
k = a.key == 109
u = t[k] - t[k][0]
d = np.load("traces.npz")
fig, ax = plt.subplots(3, 2, figsize=(13, 8.2))
blue = "#2457a6"
green = "#00796e"
red = "#c15221"
gray = "#536477"
fig.suptitle(
    "200 Hz 单策略控制  /  实车起立与跟踪，仿真快速反拨",
    x=0.065,
    y=0.98,
    ha="left",
    fontsize=17,
    color="#142945",
    weight="normal",
)
for item, title in zip(
    ax.flat,
    [
        "实车  ·  支撑板起立",
        "实车  ·  双向低速与反拨",
        "实车  ·  起立时左右轮电流请求",
        "实车  ·  双向转向",
        "实车  ·  轮程（含起立及回位）",
        "仿真  ·  250 ms 反拨失败，种子 6153630",
    ],
):
    item.set_title(title, loc="left", fontsize=12, pad=9, color="#142945")
    item.grid(axis="y", color="#dce3eb", lw=0.7)
    item.axhline(0, color="#8290a1", lw=0.65)
    item.tick_params(length=0, pad=4, labelcolor=gray)
    item.margins(x=0.01)


def pair(item, x, y1, y2, label1, label2):
    item.plot(x, y1, color=gray, lw=1.3, linestyle="--", label=label1)
    item.plot(x, y2, color=green, lw=1.2, label=label2)
    item.legend(loc="lower left", frameon=False, ncol=2, fontsize=9)


ax[0, 0].plot(t[:400], np.rad2deg(a.pitch[:400]), color=green, lw=1.6)
ax[0, 0].set_ylabel("俯仰角 (°)")
ax[1, 0].plot(t[:400], a.act_l[:400], color=blue, label="左轮", lw=1.2)
ax[1, 0].plot(t[:400], a.act_r[:400], color=red, label="右轮", lw=1.1)
ax[1, 0].legend(frameon=False, ncol=2)
ax[1, 0].set_ylabel("Iq (A)")
ax[2, 0].plot(t, a.x - a.x[0], color=green, lw=1.25)
ax[2, 0].set_ylabel("轮程估计 (m)")
pair(ax[0, 1], u, a.forward[k], a.v[k], "指令", "轮速估计")
ax[0, 1].set_ylabel("m/s")
pair(ax[1, 1], u, a.turn[k], a.yr[k], "指令", "偏航角速度")
ax[1, 1].set_ylabel("rad/s")
b = d["gpu555_g003_center_reverse"]
l = d["lqi_reverse"]
s = slice(160, 610)
ax[2, 1].plot(b[s, 0], b[s, 1], color=gray, linestyle="--", label="指令", lw=1.2)
ax[2, 1].plot(b[s, 0], b[s, SPEED], color=green, label="RL", lw=1.3)
ax[2, 1].plot(l[s, 0], l[s, SPEED], color=red, label="LQI", lw=1.1)
ax[2, 1].set_ylabel("m/s")
ax[2, 1].legend(
    loc="upper center", bbox_to_anchor=(0.8, 1.29), frameon=False, ncol=3, fontsize=8
)
for item in ax[2]:
    item.set_xlabel("时间 (s)")
fig.text(
    0.065,
    0.02,
    "左列时间从起立开始。右列上、中从运动序列开始。实车位置来自编码器与姿态估计，仿真速度来自刚体运动。",
    color=gray,
)
fig.subplots_adjust(
    left=0.072, right=0.98, bottom=0.108, top=0.885, hspace=0.56, wspace=0.21
)
fig.savefig("ground.png", dpi=155)
