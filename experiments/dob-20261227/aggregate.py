"""读取各段内存记录和独立计数。对比组按固件启动批次划分。"""

import csv
import json

import numpy as np
from scipy.optimize import linear_sum_assignment

from metrics import root, save


def getrows(file):
    return list(csv.DictReader((root / (file + ".csv")).open()))


def mean(rows, key):
    return float(np.mean([float(x[key]) for x in rows])) if rows else np.nan


def rt(f):
    with np.load(f) as a:
        m = json.loads(str(a["meta"]))
    cmd = m["cmd"].split()
    if cmd[0] not in ["LAB", "CURRENT", "STEP"]:
        return
    log = [x.split() for x in m["log"]]

    def info(k):
        return next((x for x in log if x[0] == k), [])

    ts = {x[1]: np.array(x[2:], float) for x in log if x[0] == "TIMING" and len(x) > 4}
    w = [x for x in log if x[0] == "WHEEL"]
    if len(w) != 2:
        return
    wall, isr, _loops, foc, poll = map(float, info("RT")[1:])
    total = wall * 240
    a = info("COST")
    adc, obs, n, lo, hi = map(float, a[1:]) if a else [np.nan] * 5
    busy, merged = map(float, info("DIAG")[1:]) if info("DIAG") else [np.nan] * 2
    load = info("LOAD")
    diag = info("TRACE")
    offset = ts["offset"]
    kv = {
        "batch": f.parent.name,
        "label": f.stem,
        "seconds": wall / 1e6,
        "gain": m["dob"].split()[1],
        "adc_body": 100 * adc / total,
        "irq": 100 * isr / total,
        "foc": 100 * foc / total,
        "poll": 100 * poll / total,
        "active": 100 * busy / total,
        "empty": 100 * (poll - busy) / total,
        "observer": 100 * obs / total,
        "observer_us": obs / n / 240,
        "merged": merged,
        "deadline": int(diag[1]),
        "min_us": int(diag[2]) / 80,
        "phase_avg": offset[1] - 128,
        "phase_min": lo,
        "phase_max": hi,
        "phase99": offset[3] - 128,
        "phase999": offset[4] - 128,
        "imu": ts["imu_jitter"][0],
        "imu_jitter99": ts["imu_jitter"][3],
        "wake99": ts["imu_to_control"][3],
        "estimate_avg": ts["attitude"][1],
        "estimate_max": ts["attitude"][-1],
        "upper_rate": load[1] if load else "",
        "load_us": load[2] if load else "",
        "kib": load[3] if load else "",
        "flash": load[5] if load else "",
        "calls": load[11] if load else "",
        "late": load[12] if load else "",
        "skip": load[13] if load else "",
        "cost": load[14] if load else "",
        "worst": load[15] if load else "",
        "publish": load[16] if load else "",
        "gap": load[17] if load else "",
        "age": load[18] if load else "",
        "heap": load[22] if load else "",
        "largest": load[23] if load else "",
    }
    for j, side in enumerate("lr"):
        stat = w[j]
        counts = np.array([list(map(int, z.split("/"))) for z in stat[5:]])
        kv.update(
            {
                side + "_" + k: v
                for k, v in {
                    "n": counts[:, 1].sum(),
                    "invalid": counts[:, 0].sum(),
                    "longest": int(stat[2].split("=")[1]),
                    "skip": int(stat[1].split("=")[1]),
                    "late": sum(map(int, stat[3].split("=")[1].split("/")[1:])),
                    "overwrite": int(info("PHASE")[j + 2]),
                    "adc": ts["adc10_" + side][1] / 10,
                    "adc_max": ts["adc10_" + side][-1] / 10,
                    "irq_max": ts["irq10_" + side][-1] / 10,
                    "wait_max": ts["post_" + side][-1],
                    "latch99": ts["sample_to_latch_" + side][3],
                    "latch_max": ts["sample_to_latch_" + side][-1],
                    "period_max": int(diag[5 + j]),
                    "encoder99": ts["age_" + side][3],
                    "encoder_max": ts["age_" + side][-1],
                    "encoder_n": ts["gap_" + side][0],
                    "compute": ts["compute_" + side][1],
                    "compute_max": ts["compute_" + side][-1],
                }.items()
            }
        )
    return kv


def phases():
    rows = []
    for f in sorted(root.glob("data/*/log.txt")):
        startup = 0
        for line in f.read_text().splitlines():
            if line.startswith(("RESET ", "BOOT ")):
                startup += 1
            if not line.startswith("PHSTAT "):
                continue
            v = line.split()
            a = np.concatenate([np.repeat(int(x.split("=")[0]), int(x.split("=")[1])) for x in v[4:]])
            assert len(a) == 2048 and a.sum() == int(v[3])
            rows.append(
                {
                    "batch": f.parent.name,
                    "start": startup,
                    "n": len(a),
                    "avg": a.mean(),
                    "min": a.min(),
                    "max": a.max(),
                    "p99": np.percentile(abs(a), 99),
                    "p999": np.percentile(abs(a), 99.9),
                }
            )
    save(root / "phases.csv", rows)


def match(data):
    matches = []
    for metric in ["peak", "rms"]:
        for side in "lr":
            for sign in ("-1.0", "1.0"):
                candidates = [
                    r for r in data if r["wave"] == "16" and r["wheel"] == side and r["sign"] == sign
                ]
                ref = [r for r in candidates if r["k"] == "0.0"]
                new = [r for r in candidates if r["k"] == "0.65"]
                if not ref or not new:
                    continue
                current = np.abs(
                    np.subtract.outer([float(r[metric]) for r in new], [float(r[metric]) for r in ref])
                )
                distance = np.abs(
                    np.subtract.outer([float(r["angle"]) for r in new], [float(r["angle"]) for r in ref])
                )
                distance = np.minimum(distance, 2 * np.pi - distance)
                i, j = linear_sum_assignment(current + 0.002 * distance + 10 * (current > 0.025))
                for x, y in zip(i, j):
                    row = {
                        "metric": metric,
                        "wheel": side,
                        "sign": sign,
                        "distance": distance[x, y],
                        "diff": current[x, y],
                        "matched": int(current[x, y] <= 0.025),
                    }
                    for key, record in [("plain", ref[y]), ("dob", new[x])]:
                        row.update(
                            {
                                key + "_" + k: record[k]
                                for k in (
                                    "name",
                                    "j",
                                    "request",
                                    "success",
                                    "delay",
                                    "peak",
                                    "rms",
                                    "peak_v",
                                    "jump",
                                    "travel",
                                    "initial",
                                )
                            }
                        )
                    matches.append(row)
    save(root / "matching.csv", matches)


def mechanical():
    speeds = getrows("speed")
    rows = []
    for k in ["0.0", "0.25", "0.65"]:
        for v in [0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0]:
            a = [
                r
                for r in speeds
                if r["batch"] == "q6"
                and r["name"].startswith("v")
                and r["k"] == k
                and abs(float(r["amp"])) == v
            ]
            if not a:
                continue
            row = {
                "k": k,
                "speed": v,
                "n": len(a),
                "actual": np.mean([np.sign(float(r["amp"])) * float(r["mean"]) for r in a]),
            }
            row.update(
                {
                    x: mean(a, x)
                    for x in ["v20", "v50", "v100", "traj", "stall", "req", "iq", "peak", "comp", "sat"]
                }
            )
            row.update({x: max(float(r[x]) for r in a) for x in ["long", "vpeak", "range"]})
            rows.append(row)
    save(root / "low-speed.csv", rows)
    pulses = getrows("pulses")
    summary = []
    for k in ["0.0", "0.25", "0.65"]:
        for wave in [6, 7, 16]:
            a = [
                r
                for r in pulses
                if r["k"] == k
                and int(r["wave"]) == wave
                and (
                    r["batch"] == "q6"
                    or r["batch"] == "q4"
                    and r["name"].startswith("u")
                    and r["name"][2] in "012"
                    or r["batch"] == "q8"
                    or wave == 16
                    and abs(float(r["request"]) - [0.1, 0.15, 0.2][int(r["name"].split("_")[1])]) < 0.0015
                )
            ]
            if not a:
                continue
            for states in ["all", "rest"]:
                v = a if states == "all" else [r for r in a if abs(float(r["prior_v"])) < 0.2]
                success = [r for r in v if int(r["success"])]
                row = {
                    "k": k,
                    "wave": wave,
                    "states": states,
                    "n": len(v),
                    "success": len(success),
                    "rate": len(success) / len(v),
                    "positions": len({(r["wheel"], int(float(r["initial"])) // 32) for r in v}),
                }
                for key in [
                    "req_at",
                    "iq_at",
                    "delay",
                    "post20",
                    "settled",
                    "held",
                    "peak_v",
                    "peak_acc",
                    "jump",
                    "travel",
                    "rms",
                    "peak",
                    "comp",
                    "sat",
                ]:
                    samples = np.array(
                        [
                            float(r[key])
                            for r in (success if key in ["req_at", "iq_at", "delay", "post20"] else v)
                        ]
                    )
                    for suffix, value in zip(
                        ["avg", "p95", "max"],
                        [samples.mean(), np.percentile(samples, 95), samples.max()]
                        if len(samples)
                        else [np.nan] * 3,
                    ):
                        row[key + "_" + suffix] = value
                summary.append(row)
    save(root / "breakaway.csv", summary)
    match(pulses)


if __name__ == "__main__":
    save(root / "timing.csv", [s for f in sorted(root.glob("data/*/*.npz")) if (s := rt(f))])
    phases()
    mechanical()
