"""绘制真实片段及保留轨迹，时间轴采用 MCU 序号或固定物理步。"""

import numpy as np
from real import wr
from stats import get
from suite import trial
from vehicle import read

from evaluate import actor
from sim import out, run


def additional():
    # 互不重叠的模型漂移观测。横滚是板端传感读数，不能推断绝对安装姿态。
    a, _, _ = read(out / "first")
    x = a[(a.owner == 2) & (a.seq < 220237)]
    rows = []
    for i, j in [(0, 1), (1, 5), (5, 15), (15, 60), (60, 300), (300, 900), (900, 1070)]:
        b = x[(x.seq >= x.seq[0] + 200 * i) & (x.seq < x.seq[0] + 200 * j)]
        rows.append(
            [
                i,
                j,
                len(b),
                b.roll.mean(),
                b.roll.std(),
                b.pitch.mean(),
                b.pitch.std(),
                b.rate.std(),
                b.x[-1] - b.x[0],
                np.ptp(b.x),
                b.volt.mean(),
                np.percentile(abs(b.lus.astype("i8") - b.rus), 99),
            ]
        )
    wr(
        "idle",
        "begin end received roll roll_sd pitch pitch_sd rate_sd dx span volt pair_age99",
        rows,
    )
    # 保留足够重建测试的三类文件。
    sd = {}
    for name in ["lqi", "policy555", "fit2"]:
        for case in ["long", "reverse", "switch", "ride_p", "ride_n", "m"]:
            with np.load(out / f"hold_{name}_{case}_0.npz") as z:
                sd[name + "_" + case] = z["data"]
    np.savez_compressed("traces.npz", **sd)
    cfg = []
    for name in ["cem1", "nom1", "fit2", "fit0", "anti1", "shift2"]:
        c = np.load(out / name / "domain.npz")["c"]
        for i, world in enumerate(c):
            cfg.append([name, i, *world])
    wr(
        "worlds",
        "model id pitch spin mu kt left delay_ms imu_ms bias cog friction phase voltage hit hit_s continuous roll tau slope mixed noise quant steady drag v0 rng current_ms",
        cfg,
    )
    rows = []
    for name in [
        "lqi",
        "policy555",
        "fit2",
        "cem1",
        "nom1",
        "fit1",
        "fit0",
        "scale1end",
        "scale2end",
        "fast1",
        "fp2",
    ]:
        a = get(out / f"hold_{name}.csv")
        for task, part in [
            ("core", a[:102]),
            ("contact", [r for r in a if r["case"].startswith(("support", "ride"))]),
            ("additional", a[102:]),
            ("long", [r for r in a if r["case"] == "long"]),
            ("switch", [r for r in a if r["case"] == "switch"]),
        ]:
            rows.append(
                [
                    name,
                    task,
                    len(part),
                    *[
                        sum(int(r[k]) for r in part)
                        for k in ["alive", "passed", "abort", "numerical"]
                    ],
                    sum(
                        not int(r["alive"])
                        and not int(r["abort"])
                        and not int(r["numerical"])
                        for r in part
                    ),
                    sum(float(r["duration"]) for r in part),
                ]
            )
    wr("counts", "name task n alive passed abort numerical other_exit seconds", rows)
    # 拟合使用第一段，剩余为独立数据。台架没有独立真姿态。
    rows = []
    for batch in ["batch1", "batch2"]:
        a, _, net = read(out / batch)
        for i in np.flatnonzero((a.mode == 1) & (np.roll(a.mode, 1) != 1)):
            b = a[i : i + 600]
            key = (
                "lqi"
                if a.owner[i] == 0
                else ["policy555", "cem1" if batch == "batch1" else "fit2", "nom1"][
                    net[i]
                ]
            )
            c, u = trial("support_p" if b.pitch[0] > 0 else "support_n", 6117, 0)
            c[0] = b.pitch[0]
            c[1] = 0
            c[11] = b.volt.mean()
            c[15] = b.roll.mean()
            for mode in ("base", "fitted"):
                c[2:11] = [0.68, 0.95, 1, 0.5, 4, 0, 0.18, 0.075, 1.2]
                c[19:24] = 0
                if mode == "fitted":
                    c[2] = 0.48
                    c[4] = 1.08
                    c[9] = 0.04
                    c[21] = -0.02
                y = run(c, u[:600], *actor(key))
                rows.append(
                    [
                        key,
                        b.seq[0],
                        mode,
                        len(y),
                        np.ptp(b.x),
                        np.ptp(y[:, 7]),
                        np.ptp(y[:, 17]),
                        np.argmax(b.mode == 2) * 0.005,
                        np.argmax(y[:, 22]) * 0.005 if y[:, 22].any() else np.nan,
                    ]
                )
    wr(
        "lift_fit",
        "model seq fit frames actual_odo predicted_odo predicted_true actual_capture predicted_capture",
        rows,
    )


if __name__ == "__main__":
    additional()
