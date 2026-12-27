import matplotlib
import numpy as np

from aggregate import getrows, mean
from metrics import read, root, series
from spatial import spectrum

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

for font in font_manager.findSystemFonts(fontext="otf"):
    if "NotoSansCJKsc" in font:
        font_manager.fontManager.addfont(font)
from matplotlib.ticker import PercentFormatter

plt.rcParams.update(
    {
        "font.sans-serif": ["Noto Sans CJK SC", "DejaVu Sans"],
        "axes.unicode_minus": False,
        "font.size": 10,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.grid": True,
        "grid.alpha": 0.2,
        "legend.frameon": False,
    }
)
out = root / "figures"
out.mkdir(exist_ok=True)
colors = ["#677992", "#ce742a", "#007972"]
labels = ["无补偿", "原始 0.25", "固定 0.65"]
gains = [0, 0.25, 0.65]


def savefig(fig, name):
    fig.savefig(out / (name + ".png"), dpi=150, bbox_inches="tight")
    plt.close(fig)


def motion():
    fig, ax = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    for i, gain in enumerate(gains):
        setting = {"label": labels[i], "color": colors[i]}
        data = [r for r in getrows("low-speed") if float(r["k"]) == gain]
        v = [float(r["speed"]) for r in data]
        ax[0, 0].plot(v, [float(r["v50"]) for r in data], ".-", **setting)
        ax[0, 1].plot(v, [float(r["traj"]) * 1000 for r in data], ".-", **setting)
        for axis in ax[0]:
            axis.set_xscale("log")
            axis.set_xticks(v, labels=[f"{x:g}" for x in v])
            axis.set_xlabel("机械目标速度 (rad/s)")
            axis.legend()
        f = root / f"data/q6/v{i}_3_0.npz"
        _m, _t, te, a, _x = next(read(f))
        select = (te > 0.5) & (te < 4.5)
        y = a - 0.5 * te
        ax[1, 0].plot(te[select], series(te, a, 0.02)[select], lw=1, **setting)
        ax[1, 1].plot(te[select], 1000 * (y[select] - y[select].mean()), lw=1, **setting)
    ax[0, 0].set_title("双向双轮平均 · 50 ms 速度误差 RMS (rad/s)")
    ax[0, 1].set_ylim(5, 42)
    ax[0, 1].legend(ncol=3, loc="upper center")
    ax[0, 1].set_title("相对理想角度斜坡的残差标准差 (mrad)")
    ax[1, 0].axhline(0.5, ls="--", color="#333333", lw=0.8)
    ax[1, 0].set_title("左轮 +0.5 rad/s · 原码 20 ms 速度 (rad/s)")
    ax[1, 1].set_title("同段轮角残差，减去段均值 (mrad)")
    for a in ax[1]:
        a.set_xlabel("实测时间 (s)")
    savefig(fig, "motion")


def electrical():
    fig, ax = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    for j, i in enumerate([0, 1, 2]):
        for n, code in enumerate([1, 13]):
            _m, t, _te, _a, x = next(read(root / f"data/q4/u0{i}_near{code}.npz"))
            ax[0, n].plot(t * 1000, x["iq"], color=colors[j], label=labels[j], lw=0.9)
            ax[0, n].legend()
            ax[0, n].set(xlabel="时间 (ms)", ylabel="实测 Iq (mA)")
            ax[0, n].axvline(180, color="black", ls="--", lw=0.8)
        d = [
            x
            for x in getrows("pulses")
            if x["batch"] == "q6" and x["wave"] == "6" and float(x["k"]) == gains[i]
        ]
        bins = [20, 50, 80, 100, 150, 200, 250, 300, 400]
        parts = [[z for z in d if abs(1000 * float(z["request"]) - b) < 1.5] for b in bins]
        for k, key in enumerate(("success", "peak")):
            ax[1, k].plot(bins, [mean(z, key) for z in parts], ".-", color=colors[j], label=labels[j])
            ax[1, k].set_xlabel("请求电流幅值 (mA)")
            ax[1, k].legend()
    ax[0, 0].set_title("0.13 A 脉冲 · 精确零撤销补偿")
    ax[0, 1].set_title("同形脉冲 · 零请求仍补偿（淘汰）")
    ax[1, 0].set_title("80 ms 内沿请求方向超过 0.06 rad 的比例")
    ax[1, 0].yaxis.set_major_formatter(PercentFormatter(1))
    ax[1, 1].set_title("对应脉冲实测电流峰值的均值 (A)")
    savefig(fig, "pulse")


def angle_orders():
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    curves = spectrum()
    for n, side in enumerate("lr"):
        a, b = axes[n]
        for v, ls in [(1.35, "-"), (-1.35, "--")]:
            for r, y in enumerate(curves[(side, 0.0, v, "dist")]):
                a.plot(
                    np.arange(len(y)),
                    1000 * (y - y.mean()),
                    ls,
                    color=colors[0 if v > 0 else 1],
                    lw=1,
                    alpha=0.9 if not r else 0.4,
                    label=(f"{v:+} rad/s" if not r else None),
                )
        a.set(
            xlabel="车体前进方向的机械角 (°)",
            ylabel="去均值扰动电流 (mA)",
            title="左右"[n] + "轮 · 两次旋转对照",
        )
        a.legend()
        for i, g in enumerate((0.0, 0.65)):
            x = np.mean(curves[(side, g, 1.35, "dist")], axis=0)
            y = np.mean(curves[(side, g, -1.35, "dist")], axis=0)
            h = np.abs(np.fft.rfft((x + y) * 0.5)) * 2000 / len(x)
            b.plot(np.arange(1, 101), h[1:101], color=colors[2 * i], label=labels[2 * i], lw=1.2)
        for k in (12, 14, 28, 36, 84):
            b.axvline(k, lw=0.7, color="#aaaaaa", ls=":")
        b.set(xlabel="机械阶次（每圈次数）", ylabel="单边幅值 (mA)", title="正反向平均分量频谱")
        b.legend()
    savefig(fig, "orders")


def windows():
    a = np.loadtxt(root / "window.csv", skiprows=1, delimiter=",")
    a = a[(a[:, 1] == 0) & (a[:, 0] >= 460)]
    fig, (p, q) = plt.subplots(1, 2, figsize=(11, 3.6), layout="constrained")
    for field, text, col in [
        (7, "原触发", colors[0]),
        (11, "仅提前", colors[1]),
        (15, "提前并等到有效窗口", colors[2]),
    ]:
        p.plot(a[:, 0] * 0.001, a[:, field] / 80, ".-", label=text, color=col)
    p.set(xlabel="电压幅值 / 母线电压", ylabel="最小首相裕量 (µs)", title="全角度扫描 · 名义时序")
    p.axhline(0, ls="--", color="black")
    p.legend()
    for j, channel in enumerate([0, 1]):
        r = [x for x in getrows("hist") if x["batch"] == "q6" and int(x["ch"]) == channel]
        q.plot(
            [int(x["label"][4:8]) / 80 for x in r],
            [float(x["sigma"]) for x in r],
            ".-",
            label="左轮" + "AB"[j] + "相",
            color=colors[j],
        )
    q.set(xlabel="触发下限 (µs)", ylabel="原始码标准差", title="零目标 PWM 运行 · 不剔除离群点")
    q.legend()
    savefig(fig, "windows")


if __name__ == "__main__":
    motion()
    electrical()
    angle_orders()
    windows()
