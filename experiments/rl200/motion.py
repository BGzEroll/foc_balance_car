"""用同一 MCU 指令窗口比较实车 LQI 与单策略运动，按序号定位时间，不补缺帧。"""

import csv

import numpy as np

from logs import read

rows = []


def measure(label, b):
    t = b.seq - b.seq[0]
    f, v = b.forward, b.v
    short = abs(f) == np.float32(0.048)
    travel = []
    for edge in (420, 730):
        i, j = np.searchsorted(t, [edge, edge + 80])
        assert t[i] == edge and t[j] == edge + 80
        travel.append(abs(b.x[j] - b.x[i]))
    rows.append(
        {
            "model": label,
            "seq": b.seq[0],
            "received": len(t),
            "v_pos": v[f > 0.06].mean(),
            "v_neg": v[f < -0.06].mean(),
            "short_n": short.sum(),
            "short_gain": (f[short] @ v[short]) / (f[short] @ f[short]),
            "short_rmse": np.mean((f[short] - v[short]) ** 2) ** 0.5,
            "stop_pp": np.ptp(b.x[t >= 1100]),
            "brake": np.mean(travel),
            "pitch_rms": np.mean(b.pitch**2) ** 0.5,
            "iq_rms": np.mean((b.liq**2 + b.riq**2) * 0.5) ** 0.5,
        }
    )


ground = read("ground.npz")
with open("paired.csv") as pairs:
    for r in csv.DictReader(pairs):
        i = np.searchsorted(ground.seq, int(r["start"]))
        measure("LQI_" + r["group"], ground[i : i + 1300])
with np.load("board.npz") as board:
    for name in board.files:
        a = board[name].view(np.recarray)
        measure(name, a[a.key == 109])
with open("motion.csv", "w") as f:
    writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
