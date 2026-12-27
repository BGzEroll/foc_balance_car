"""按同一时间窗聚合，共用制动配对。"""

import csv

import numpy as np
from real import wr
from suite import stop_columns

from sim import out


def get(file):
    with open(file) as f:
        return list(csv.DictReader(f))


def avg(rows, k):
    v = [float(x[k]) for x in rows if x[k] != "" and np.isfinite(float(x[k]))]
    if k == "phase" and v:
        return round(float(np.angle(np.exp(1j * np.deg2rad(v)).mean(), deg=True)), 5)
    return round(np.mean(v), 6) if v else ""


def agg(file, a, keys, fields):
    rows = []
    for key in dict.fromkeys(tuple(r[k] for k in keys) for r in a):
        b = [r for r in a if tuple(r[k] for k in keys) == key]
        rows.append([*key, len(b), *[avg(b, k) for k in fields]])
    wr(file, keys + ["n"] + fields, rows)


def match(source, a):
    # 同任务、同方向、初速度差最小的非重复配对。仿真还匹配种子。
    ref = [r for r in a if r["model"] == "policy555"]
    result = []
    for name in dict.fromkeys(r["model"] for r in a):
        if name == "policy555":
            continue
        b = [r for r in a if r["model"] == name]
        pairs = []
        for i, x in enumerate(ref):
            for j, y in enumerate(b):
                if source == "sim" and any(x[k] != y[k] for k in ["seed", "frame"]):
                    continue
                if source == "road" and x["cmd"] != y["cmd"]:
                    continue
                vx, vy = float(x["v0"]), float(y["v0"])
                if vx * vy > 0 and abs(vx - vy) <= 0.015:
                    pairs.append((abs(vx - vy), i, j))
        left = set()
        right = set()
        for diff, i, j in sorted(pairs):
            if i in left or j in right:
                continue
            left.add(i)
            right.add(j)
            for mode, r in [("555", ref[i]), ("candidate", b[j])]:
                result.append(
                    [
                        name,
                        mode,
                        int(np.sign(float(r["v0"]))),
                        r.get("seed", r.get("seq")),
                        diff,
                        *[r[k] for k in stop_columns],
                    ]
                )
    wr(source + "_pairs", ["model", "arm", "sign", "key", "dv", *stop_columns], result)
    agg(
        source + "_matched",
        get(source + "_pairs.csv"),
        ["model", "arm", "sign"],
        stop_columns,
    )


def summary():
    sim = []
    brakes = []
    for f in sorted(out.glob("hold_*.csv")):
        a = get(f)
        for i, r in enumerate(a):
            r["suite"] = "core" if i < 102 else "extra"
            r["lost"] = int(
                not int(r["alive"]) and not int(r["abort"]) and not int(r["numerical"])
            )
            r["fell"] = r["lost"]
            r["no_rise"] = int(r["abort"])
        sim.extend(a)
        brakes.extend(
            [
                r
                for r in get(out / ("stop_" + a[0]["model"] + ".csv"))
                if r["case"] in ("step", "low", "stepneg", "lowneg", "brake", "m", "n")
            ]
        )
    cols = list(sim[0])[3:-2] + ["lost"]
    agg("cases", sim, ["model", "case"], cols)
    agg("totals", sim, ["model", "suite"], cols)
    match("sim", brakes)
    road = [r for r in get("road.csv") if r["owner"] == "2" and r["batch"] != "first"]
    agg("means", road, ["model"], list(road[0])[5:])
    stops = [r for r in get("brake.csv") if r["owner"] == "2" and r["batch"] != "first"]
    match("road", stops)
    for r in stops:
        r["sign"] = str(np.sign(float(r["v0"])))
    agg("stops", stops, ["model", "sign"], stop_columns)
    split = [r for f in sorted(out.glob("split_*.csv")) for r in get(f)]
    agg("factors", split, ["model", "case", "mode"], list(split[0])[4:])
    extra = [r for f in sorted(out.glob("post_*.csv")) for r in get(f)]
    if extra:
        agg("followup", extra, ["model", "case"], list(extra[0])[3:])


if __name__ == "__main__":
    summary()
