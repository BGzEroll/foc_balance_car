import csv
import math
from itertools import product
from xml.etree import ElementTree as ET

import numpy as np

from calibrate import currents, lifts, moves, report, segment
from sim import config, load, out

b = segment(lifts[0], 220)


def model(length, drag, tc):
    m = ET.parse(out / "scene.xml")
    for side, name, angle in [(1, "p", 1.071), (-1, "n", 0.961)]:
        g = m.find(f'.//geom[@name="support_{name}"]')
        x = side * (length * math.cos(angle) + 0.0295 * math.sin(angle))
        z = length * math.sin(angle) - 0.0295 * math.cos(angle)
        g.set("fromto", f"{x} -.036 {z} {x} .036 {z}")
        g.set("friction", f"{drag} .004 .0001")
    m.find("worldbody/geom").set("solref", f"{tc} 1")
    m.write(out / "variant.xml")
    load("variant")


settings = np.loadtxt("fit.txt", dtype="f")
rows = []
for l, drag, tc in product(
    [0.035, 0.043, 0.050, 0.06], [0.1, 0.33, 0.55], [0.006, 0.012, 0.02]
):
    model(l, drag, tc)
    for mu, st, imu in product([0.48, 0.68, 0.9], [0.95, 1.03, 1.1], [2, 4]):
        c = settings.copy()
        c[2:4] = mu, st
        c[6] = imu
        z = report(c, b)
        loss = z[:4] @ [4, 1, 0.15, 4] + abs(z[4] - b.v[64]) + abs(z[6] - np.ptp(b.x))
        rows.append((loss, l, drag, tc, mu, st, imu, *z))
rows.sort()
for row in rows[:5]:
    print(np.round(row, 4))
np.savetxt(
    "contact.csv",
    rows,
    delimiter=",",
    fmt="%.7g",
    header="loss,length,drag,tc,mu,strength,imu,pitch,v,iq,timing,capture_v,peak,range,yaw,tail",
)
_, l, drag, tc, mu, strength, imu, *_ = rows[0]
model(l, drag, tc)
(out / "fitted.xml").write_bytes((out / "variant.xml").read_bytes())
settings[2:4] = mu, strength
settings[6] = imu
np.savetxt("chosen.txt", settings[None], fmt="%.7g")
with open("validation.csv", "w") as f:
    w = csv.writer(f, lineterminator="\n")
    w.writerow(
        [
            "model",
            "case",
            "split",
            "pitch_rmse",
            "v_rmse",
            "iq_rmse",
            "capture_err",
            "capture_v",
            "peak",
            "range",
            "yaw_rmse",
            "tail",
            "replay_iq",
            "samples",
        ]
    )
    for name in ["scene", "fitted"]:
        load(name)
        for task, ids, n in [("lift", lifts, 220), ("motion", moves[[0, -1]], 1300)]:
            for i, k in enumerate(ids):
                b = segment(k, n)
                c = settings.copy() if name == "fitted" else config(1.071)
                if task == "motion":
                    c[0] = b.pitch[0]
                w.writerow(
                    [
                        name,
                        task,
                        ["fit", "holdout"][i],
                        *report(c, b).round(6),
                        *currents(c, b),
                    ]
                )
