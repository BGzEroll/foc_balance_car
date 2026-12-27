"""生成冻结试验逐工况表，另存统一策略和 LQI 的同指令代表轨迹。"""

import csv
from pathlib import Path

from rank import summarize
from sim import np, out


def write(name, rows):
    with open(name, "w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


files = sorted(Path(".").glob("blind_*.csv"))
write("final.csv", [summarize(f) for f in files])
write("screen_test.csv", [summarize(f) for f in sorted(out.glob("test_*.csv"))])
rows = []
samples = {}
for f in files:
    with f.open() as stream:
        data = list(csv.DictReader(stream))
    for key in dict.fromkeys(r["case"] for r in data):
        part = [r for r in data if r["case"] == key]
        name = part[0]["name"]
        row = {"name": name, "case": key, "n": len(part)}
        for k in part[0]:
            if k in ("case", "name", "seed"):
                continue
            q = [float(r[k]) for r in part if r[k] != ""]
            row[k] = (
                sum(q)
                if k in ["alive", "passed", "fell", "numerical", "recover", "no_rise"]
                else round(np.mean(q), 6)
                if q
                else ""
            )
        rows.append(row)
        if key in ["ride_p", "reverse", "brake", "lag", "long"] and name in (
            "gpu555_g003_center",
            "lqi",
        ):
            samples[name + "_" + key] = np.load(out / f"blind_{name}_{key}_0.npz")[
                "data"
            ]
write("by_case.csv", rows)
np.savez_compressed("traces.npz", **samples)
