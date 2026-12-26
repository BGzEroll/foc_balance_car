"""从未删选样本的板内汇总、阶跃点和正弦正规方程复算结果。依赖 numpy、matplotlib。"""

import csv
import re
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

root = Path(__file__).resolve().parent
data = root / "data"
summary = root / "summary"
summary.mkdir(exist_ok=True)


def write(name, fields, values):
    with (summary / (name + ".csv")).open("w", newline="") as f:
        out = csv.writer(f, lineterminator="\n")
        out.writerow(fields.split())
        out.writerows(values)


def records(name):
    return [
        line.split()
        for line in (data / (name + ".txt")).read_text().splitlines()
        if line
    ]


def sweeps(name):
    # 不假定采样正交，连同直流项拟合，以真实 PI 参考的基波作分母。
    dec, scale = 1, 1
    for row in records(name):
        if row[:2] == ["HOST", "PI"]:
            scale = float(row[2])
        if row[0] == "MODE":
            dec = int(row[1])
        if row[0] != "CURRENT":
            continue
        axis, wheel, hz, n, s, c, ss, cc, sc, y, ys, yc, u, us, uc = map(float, row[1:])
        if not n:
            continue
        a, b, _ = np.linalg.solve(
            [[ss, sc, s], [sc, cc, c], [s, c, n]], [[ys, us], [yc, uc], [y, u]]
        )
        g = (a[0] + 1j * b[0]) / (a[1] + 1j * b[1])
        yield [
            name,
            5000 if name in ("main", "fast85", "dual5") else 10000 // dec,
            scale,
            "dq"[int(axis)],
            int(wheel),
            int(hz),
            int(n),
            round(abs(g), 5),
            round(np.angle(g, deg=True), 3),
        ]


def steps(name):
    n = [0, 0]
    previous = [-1, -1]
    scale = 1
    for row in records(name):
        if row[:2] == ["HOST", "PI"]:
            scale = float(row[2])
        if row[0] == "POINT":
            i = int(row[1])
            us, r, d, q, speed = map(float, row[2:])
            if us < previous[i]:
                n[i] += 1
            previous[i] = us
            sign = 1 if i else -1
            yield [name, scale, i, n[i], us, sign * r, d, sign * q, speed]


def loads(name):
    for row in records(name):
        if row[0] != "LOAD" or row[1] == "oom":
            continue
        cycles, blocks = map(int, row[9:11])
        blocks_per_ref = 64 if name in ("load", "quality") else 128
        yield [name] + row[1:] + [round(cycles * blocks / blocks_per_ref / 240, 2)]


def adc(name):
    for row in records(name):
        if row[0] == "ADC":
            div, wait, cycle, ch, n, total, minimum, x, xx, lo, hi, diff = map(
                int, row[1:]
            )
            if n:
                yield [
                    name,
                    div,
                    wait,
                    cycle,
                    ch,
                    n,
                    round(total / n / 240, 3),
                    round(minimum / 240, 3),
                    round(x / n, 3),
                    round(np.sqrt(xx / n - (x / n) ** 2), 3),
                    hi - lo,
                    round(diff / n, 3),
                ]


def trials(name):
    setting = "-"
    cmd = "-"
    for row in records(name):
        if row[0] in ("MODE", "IMU") or (row[0] == "PHASE" and len(row) == 2):
            setting = " ".join(row)
        if row[0] == "HOST" and row[1] in ("LOAD", "CURRENT", "STEP"):
            cmd = " ".join(row[1:])
        if row[:2] == ["TIMING", "STARTED"]:
            stats = {}
            wheel = []
            sig = []
            overwritten = ["", ""]
            deadline = margin = ""
        if row[0] == "TIMING" and len(row) == 9:
            stats[row[1]] = list(map(float, row[2:]))
        if row[0] == "SIG":
            sig.append(list(map(float, row[1:])))
        if row[0] == "RT":
            rt = list(map(float, row[1:]))
        if row[0] == "PHASE" and len(row) == 4:
            overwritten = row[2:4]
        if row[0] == "TRACE":
            deadline, margin = row[1:3]
        if row[0] == "WHEEL":
            wheel.append(list(map(int, re.findall(r"\d+", " ".join(row)))))
            if len(wheel) != 2:
                continue
            for i, key in enumerate(("l", "r")):
                w = wheel[i]
                n = sum(w[7::2])
                invalid = sum(w[6::2])
                if not n:
                    continue
                yield [
                    name,
                    setting,
                    cmd,
                    i,
                    n,
                    invalid,
                    *w[:6],
                    overwritten[i],
                    deadline,
                    margin,
                    *stats["sample_to_latch_" + key][1:],
                    *stats["age_" + key][1:],
                    round(stats["adc10_" + key][1] / 10, 4),
                    stats["compute_" + key][1],
                    *(
                        [round(np.sqrt(sig[i][j] / sig[i][0]), 5) for j in (1, 2)]
                        + [
                            round(sig[i][6], 2),
                            int(sig[i][8]),
                            int(sig[i][9]),
                            int(sig[i][10]),
                            round(sig[i][0] * 1e6 / rt[0], 2),
                        ]
                        if sig and sig[i][0]
                        else [""] * 7
                    ),
                ]


names = sorted(f.stem for f in data.glob("*.txt"))
sweep = [r for name in names for r in sweeps(name)]
write("sweep", "run rate gain axis wheel Hz samples amplitude phase_deg", sweep)
write(
    "loads",
    "run Hz nominal_us KiB duration_ms flash mask amplitude frequency cal_cycles blocks n late skipped mean_us max_us max_release_to_publish_us max_gap_us max_imu_age_us speed bus_min bus_max free largest witness calibrated_us",
    (r for name in names for r in loads(name)),
)
write(
    "adc",
    "run div amp_wait cycle channel n mean_us min_us mean_code sigma_code pp_code first_minus_second",
    (r for name in names for r in adc(name)),
)
write(
    "trials",
    "run setting command wheel n invalid skipped max_streak first extra1 extra2 extra3plus overwritten group_waits min_ticks latch_mean p50 p99 p999 p9999 max age_mean age50 age99 age999 age9999 age_max adc_us compute_us id_rms error_rms max_rad_s shifted min_a max_a update_Hz",
    (r for name in names for r in trials(name)),
)
points = [r for name in ("step", "compare", "regression", "final") for r in steps(name)]
metrics = []
fig, ax = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
for name, gain, repeat, label in [
    ("step", 1, 0, "main"),
    ("compare", 1, 0, "10 kHz x1"),
    ("final", 1.4, 0, "10 kHz x1.4"),
]:
    for i in (0, 1):
        subset = np.array([v[4:] for v in points if v[:4] == [name, gain, i, repeat]])
        t, r, d, q, _ = subset.T
        edge = np.where(r > 0)[0][0]
        t -= t[edge]
        interval = (t >= 0) & (t < 7000)
        peak = max(q[interval])
        rise = [t[interval & (q >= threshold)][0] for threshold in (0.05, 0.45)]
        metrics.append(
            [name, gain, i, *rise, rise[1] - rise[0], peak, round(np.std(q[t < 0]), 5)]
        )
        if i == 0:
            ax[0, 0].plot(t / 1000, q, label=label)
            if name == "final":
                ax[0, 0].step(t / 1000, r, where="post", color="black", alpha=0.4)
    pick = np.array(
        [
            v[5:]
            for v in sweep
            if v[0]
            == ("main" if name == "step" else "final" if name == "final" else "quality")
            and v[1] == (5000 if name == "step" else 10000)
            and v[2] == gain
            and v[3:5] == ["q", 0]
        ]
    )
    ax[0, 1].plot(pick[:, 0], 20 * np.log10(pick[:, 2]), "o-", label=label)
    ax[1, 1].plot(pick[:, 0], pick[:, 3], "o-", label=label)
write("steps", "run scale wheel t10_us t90_us rise_us peak_A pre_sigma_A", metrics)
for name in ("A", "B", "fast85", "final"):
    latency = [v for v in records(name) if v[:2] == ["TIMING", "sample_to_latch_r"]][-1]
    ax[1, 0].plot(
        ["50", "99", "99.9", "99.99", "max"],
        list(map(float, latency[4:])),
        marker=".",
        label=name,
    )
for a, title, x, y in [
    (ax[0, 0], "Left wheel step", "ms", "Iq (A)"),
    (ax[0, 1], "Raw q-axis gain", "Hz", "dB"),
    (ax[1, 0], "Right sample to TEZ", "percentile", "us"),
    (ax[1, 1], "Raw q-axis phase", "Hz", "deg"),
]:
    a.set(title=title, xlabel=x, ylabel=y)
    a.grid(alpha=0.25)
    a.legend(fontsize=8)
ax[0, 1].axhline(-3, ls="--", color="gray")
fig.savefig(summary / "comparison.png", dpi=155)

# 每一轮完整汇总分别记录。IMU 试验在静态后追加一段双向负载。
imu = []
for row in records("imu"):
    if row[0] == "IMU":
        hz, dlpf, result = map(int, row[1:])
    elif row[0] == "LOAD":
        amp = float(row[7])
    elif row[:2] == ["TIMING", "age_r"]:
        age = row[3:7]
    elif row[:2] == ["TIMING", "imu_jitter"]:
        jitter = row[5]
    elif row[:2] == ["TIMING", "attitude"]:
        estimate = row[3]
    elif row[0] == "SENSE":
        n, g2, a2, p2, peak = map(float, row[1:])
        imu.append(
            [
                hz,
                dlpf,
                result,
                amp,
                int(n),
                *age,
                jitter,
                estimate,
                round(np.sqrt(g2 / n), 6),
                round(np.sqrt(a2 / n), 6),
                round(np.sqrt(p2 / n), 6),
                peak,
            ]
        )
write(
    "imu",
    "Hz DLPF pending amplitude n right_mean p50 p99 p999 jitter99 attitude_mean gyro_y_rms accel_x_rms angle_y_rms angle_y_peak",
    imu,
)
fig, ax = plt.subplots(1, 2, figsize=(11, 4), layout="constrained")
for hz in (100, 200, 250, 500):
    samples = np.array(
        [
            [float(row[2]), float(row[16])]
            for row in loads("budget")
            if int(row[1]) == hz
        ]
    )
    ax[0].plot(
        samples[:, 0] / 1000,
        samples[:, 1] * hz / 10000,
        "o-",
        label=f"{hz} Hz",
        markersize=4,
    )
ax[0].axhline(100, color="gray", ls="--")
ax[0].set(
    title="Core 0 deadline sweep",
    xlabel="Nominal work (ms)",
    ylabel="Worst publication time (% of period)",
)
for dlpf in range(3):
    samples = np.array(
        [[r[0], float(r[5]), float(r[7])] for r in imu if r[1] == dlpf and r[3] > 0]
    )
    ax[1].plot(samples[:, 0], samples[:, 1], "o-", label=f"DLPF {dlpf} mean")
    ax[1].plot(
        samples[:, 0],
        samples[:, 2],
        ".--",
        color=ax[1].lines[-1].get_color(),
        alpha=0.75,
    )
ax[1].set(title="Right encoder age, dashed = P99", xlabel="IMU reads/s", ylabel="us")
for a in ax:
    a.grid(alpha=0.25)
    a.legend(fontsize=8)
fig.savefig(summary / "budget.png", dpi=150)
