"""手柄回中对照。输入是归一化杆量，输出是 MuJoCo 车身真值，未模拟 BLE 射频链路。"""

import numpy as np


def stick(v):
    # 复现 gamepad.cpp 的 Xbox 轴量化、符号和 3% 死区。
    raw = np.clip(np.rint(32768 - v * 32768), 0, 65535)
    u = (32768 - raw) / 32768
    return np.sign(u) * np.maximum(0, np.abs(u) - 0.03) / 0.97


def exercise(j, case, scale):
    rng = np.random.default_rng(84296 + j)
    t = np.arange(1250)
    # 同一对象新旧映射共用 5～20 ms 的手柄报告间隔和同一松杆形状。
    edges = np.cumsum(rng.integers(1, 5, size=len(t)))
    sample = np.maximum.accumulate(np.where(np.isin(t, edges), t, 0))
    x = np.interp(sample, [0, 200, 240, 640, 652], [0, 0, 1, 1, 0])
    if case == "flick":
        x = np.interp(sample, [0, 200, 224, 300, 308], [0, 0, 1, 1, 0])
    sign = (-1) ** j
    yaw = (-1) ** (j // 2)
    a = np.zeros((len(t), 7), "f")
    if case != "spin":
        a[:, 0] = stick(sign * x * (0.515 if case == "half" else 1.0)) * 0.9 * scale
    if case in ("spin", "both"):
        a[:, 1] = stick(yaw * x) * np.pi * scale
    return a


def check():
    from bench import classify, distribution, params
    from world import run

    p = params("holdfinal")
    for j in range(12):
        c = distribution(743201 + j, j >= 8)
        for case in ("full", "half", "flick", "both", "spin"):
            for scale in (1, 2 / 3):
                a = exercise(j, case, scale)
                end = np.flatnonzero(np.any(a[:, :2] != 0, axis=1))[-1] + 1
                y = run(p[0], c, a, *p[1:])[0]
                status = classify(y, len(a))
                row = dict(
                    case=case,
                    trial=j,
                    limit=round(0.9 * scale, 1),
                    status=status,
                    v0=np.nan,
                    peak_v=np.nan,
                    first_slow_s=np.nan,
                    ref_before_m=np.nan,
                    iq_before=np.nan,
                    iq_release=np.nan,
                    brake_m=np.nan,
                    net_m=np.nan,
                    extra_m=np.nan,
                    yaw0=np.nan,
                    yaw_travel=np.nan,
                    stop_s=np.nan,
                    iq_jump=np.nan,
                )
                if status == "time":
                    z = y[end:]
                    x = z[:, 17] - z[0, 17]
                    stable = (abs(z[:, 18]) < 0.03) & (abs(z[:, 20]) < 0.1)
                    idx = np.flatnonzero(
                        np.convolve(stable.astype(int), np.ones(60), "valid") == 60
                    )
                    sign = (-1) ** j
                    slow = np.flatnonzero(sign * z[:, 18] < 0.03)
                    row.update(
                        first_slow_s=slow[0] * 0.005
                        if len(slow) and case != "spin"
                        else np.nan,
                        ref_before_m=sign * (y[end - 1, 30] - y[end - 1, 7]),
                        iq_before=sign * y[end - 1, 11:13].mean(),
                        iq_release=sign * z[0, 11:13].mean(),
                        v0=abs(z[0, 18]),
                        peak_v=abs(z[:, 18]).max(),
                        brake_m=abs(x).max(),
                        net_m=abs(x[-1]),
                        extra_m=np.abs(np.diff(x)).sum() - abs(x[-1]),
                        yaw0=abs(z[0, 20]),
                        yaw_travel=abs(np.unwrap(z[:, 27]) - z[0, 27]).max(),
                        stop_s=idx[0] * 0.005 if len(idx) else np.nan,
                        iq_jump=abs(z[0, 11:13].mean() - y[end - 1, 11:13].mean()),
                    )
                yield row


if __name__ == "__main__":
    from bench import wr

    assert np.allclose(
        stick(np.array([-1, -0.03, 0, 0.03, 1.0])), [-1, 0, 0, 0, 1], atol=4e-5
    )
    rows = list(check())
    wr("results/pad_brake.csv", rows)
    for key in ("full", "half", "flick", "both", "spin"):
        for limit in (0.9, 0.6):
            group = [
                r
                for r in rows
                if r["case"] == key and r["limit"] == limit and r["status"] == "time"
            ]
            print(
                key,
                limit,
                len(group),
                sum(np.isfinite(r["stop_s"]) for r in group),
                *[
                    round(np.nanmedian([r[q] for r in group]), 4)
                    if any(np.isfinite(r[q]) for r in group)
                    else np.nan
                    for q in list(group[0])[4:]
                ],
            )
