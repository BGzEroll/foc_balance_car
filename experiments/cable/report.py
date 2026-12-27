"""由逐条记录生成分组和速度配对，时间窗不足、跌倒和无响应分别保留。"""

import csv
import gzip
from pathlib import Path

import numpy as np

from metrics import write

folder = Path("results")


def read(name):
    f = folder / (name + ".csv")
    with f.open() if f.exists() else gzip.open(str(f) + ".gz", "rt") as handle:
        return list(csv.DictReader(handle))


def num(r, k):
    return float({"True": 1, "False": 0}.get(r.get(k), r.get(k) or "nan"))


def values(a, k):
    return [num(r, k) for r in a if np.isfinite(num(r, k))]


def med(a, k):
    return np.median(values(a, k)) if values(a, k) else np.nan


def summary():
    runs = read("ground")
    for r in runs:
        r["root"] = "C" if r["batch"] == "repeat" else r["batch"][-1]
    rows = []
    for tag in "0ABCD":
        for key in "LRUVXYZM":
            for n in (320, 600, 1000, 1600):
                q = [
                    r
                    for r in runs
                    if r["root"] == tag and r["key"] == key and int(r["n"]) == n
                ]
                b = [r for r in q if r["status"] == "ok"]
                if not q:
                    continue
                z = dict(
                    batch=tag,
                    key=key,
                    n=n,
                    attempts=len(q),
                    valid=len(b),
                    gaps=sum(r["status"] == "gap" for r in q),
                    motion=sum(num(r, "moved") for r in b),
                    strict_n=len(values(b, "strict")),
                    loose_n=len(values(b, "loose")),
                    restart_n=sum(values(b, "restart")),
                    reached=sum(num(r, "gain") >= 0.9 for r in b),
                )
                for k in (
                    "gain",
                    "t50",
                    "yaw_gain",
                    "v0",
                    "pre",
                    "req0",
                    "reqmax",
                    "iq0",
                    "iqmax",
                    "peak",
                    "peak_time",
                    "zero",
                    "extra_time",
                    "brake",
                    "back",
                    "reverse",
                    "travel",
                    "net",
                    "extra",
                    "strict",
                    "loose",
                    "held",
                    "tail",
                    "rate_tail",
                    "w_tail",
                    "drift",
                    "ptp",
                    "final_v",
                ):
                    z[k] = med(b, k)
                    if k in (
                        "brake",
                        "back",
                        "travel",
                        "strict",
                        "extra",
                        "tail",
                    ) and values(b, k):
                        z[k + "_90"], z[k + "_max"] = np.percentile(
                            values(b, k), [90, 100]
                        )
                rows.append(z)
    write(folder / "summary.csv", rows)
    # 同侧、相近起点和速度，不重复使用，先按速度和像素距离排序。
    pairs = []
    for key in "LR":
        sub = [
            r
            for r in runs
            if r["key"] == key and r["status"] == "ok" and r["n"] == "600"
        ]
        todo = []
        for old in [r for r in sub if r["root"] == "0"]:
            for new in [r for r in sub if r["root"] == "C"]:
                dx = abs(num(old, "px0") - num(new, "px0"))
                dv = abs(num(old, "v0") - num(new, "v0"))
                if dx <= 45 and dv <= 0.025:
                    todo.append((dv / 0.025 + dx / 45, old, new))
        used = set()
        for _, a, b in sorted(todo, key=lambda x: x[0]):
            if a["seq"] in used or b["seq"] in used:
                continue
            used.update([a["seq"], b["seq"]])
            pairs.append(
                dict(
                    key=key,
                    batch=b["batch"],
                    **{
                        prefix + k: r[k]
                        for prefix, r in [("old_", a), ("new_", b)]
                        for k in (
                            "seq",
                            "px0",
                            "v0",
                            "brake",
                            "back",
                            "travel",
                            "strict",
                        )
                    },
                )
            )
    write(folder / "pairs.csv", pairs)
    for r in rows:
        if r["key"] in "LR" and r["batch"] in "0C" and r["n"] in (320, 600, 1000, 1600):
            print(
                r["batch"],
                r["key"],
                r["n"],
                r["attempts"],
                r["valid"],
                r["strict_n"],
                r["loose_n"],
                r["restart_n"],
                *np.round(
                    [
                        r[k]
                        for k in (
                            "v0",
                            "brake",
                            "back",
                            "extra",
                            "strict",
                            "held",
                            "tail",
                        )
                    ],
                    4,
                ),
            )


def sim():
    a = read("final")
    table = []
    for tag in dict.fromkeys(r["model"] for r in a):
        sub = [r for r in a if r["model"] == tag]
        for case in dict.fromkeys(r["case"] for r in sub):
            group = [r for r in sub if r["case"] == case]
            b = [r for r in group if r["status"] == "time"]
            row = dict(
                model=tag,
                case=case,
                attempts=len(group),
                valid=len(b),
                motion=sum(
                    num(r, "peak_motion") > 0.0005 or num(r, "turn_motion") > 0.004
                    for r in b
                ),
                captured=len(values(b, "first_anchor")),
                under=sum(num(r, "reach") == 0 for r in b),
            )
            for k in (
                "v0_600",
                "peak_600",
                "vgain",
                "wgain",
                "verr",
                "werr",
                "t50",
                "t_reverse",
                "ripple",
                "stop_ratio",
                "first_anchor",
                "secondary",
                "remaining_error",
                "during_release",
                "force",
                "tension",
                "strict_600",
                "brake_600",
                "back_600",
                "travel_600",
                "extra_600",
                "tail_600",
                "tail_1200",
                "drift_1200",
            ):
                v = values(b, k)
                row[k] = np.median(v) if v else np.nan
                if v and k in ("back_600", "brake_600", "strict_600", "tail_600"):
                    row[k + "_90"], row[k + "_max"] = np.percentile(v, [90, 100])
            for t in ("320", "600", "1200"):
                row["settled" + t] = len(values(b, "strict_" + t))
                row["restart" + t] = sum(values(b, "restart_" + t))
            table.append(row)
    write(folder / "simulation.csv", table)
    paired = read("paired")
    rows = []
    for tag in dict.fromkeys(r["model"] for r in paired):
        for k in ("no_line", "pull", "loose", "release"):
            for s in (-1, 1):
                a = [
                    r
                    for r in paired
                    if r["model"] == tag
                    and r["case"] == k
                    and int(r["sign"]) == s
                    and r["status"] == "time"
                ]
                for target in (0.18, 0.35, 0.5):
                    sel = []
                    for j in range(20):
                        q = [
                            r
                            for r in a
                            if int(r["j"]) == j and abs(num(r, "v0") - target) < 0.03
                        ]
                        if q:
                            sel.append(min(q, key=lambda r: abs(num(r, "v0") - target)))
                    rows.append(
                        dict(
                            model=tag,
                            case=k,
                            sign=s,
                            target=target,
                            valid=len(sel),
                            total=10,
                            strict_n=len(values(sel, "strict")),
                            **{
                                f: med(sel, f)
                                for f in (
                                    "v0",
                                    "brake",
                                    "back",
                                    "travel",
                                    "extra",
                                    "strict",
                                    "unload",
                                    "gain",
                                )
                            },
                        )
                    )
    write(folder / "equal_speed.csv", rows)


if __name__ == "__main__":
    summary()
    sim()
