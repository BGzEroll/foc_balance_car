"""复核 UART 数据、S3 推理、姿态窗口和时序分位。"""

import re
import sys
from pathlib import Path

import numpy as np

from logs import dtype

extra = [(k, "<u4") for k in ["owner", "infer", "total"]] + [
    (k, "<f4") for k in ["act_l", "act_r", "roll", "roll_rate"]
]
board = np.dtype(dtype.descr + extra)


def check(folder, weight):
    folder = Path(folder)
    a = np.fromfile(folder / "data.bin", board).view(np.recarray)
    events = (folder / "events.log").read_bytes().decode(errors="replace")
    vs = re.findall(r"VECTOR (\d+) ([-.\de+]+) ([-.\de+]+)", events)
    if vs:
        v = np.load(folder / "vectors.npz")
        pred = np.array(vs[-96:], float)
        print(
            "parity",
            len(pred),
            np.max(abs(pred[:, 1:] - v["python"][pred[:, 0].astype(int)])),
            np.max(abs(pred[:, 1:] - v["cpp"][pred[:, 0].astype(int)])),
        )
    print(
        "total",
        len(a),
        "gaps",
        np.sum(np.diff(a.seq) - 1),
        "dt",
        a.dt.min(),
        a.dt.max(),
    )
    intact = (abs(a.lus.astype("i8") - a.us) < 1000) & (
        abs(a.rus.astype("i8") - a.us) < 1000
    )
    print("timestamp mismatch", (~intact).sum())
    a = a[intact]
    for owner in range(3):
        b = a[(a.owner == owner) & (a.infer > 0)]
        if not len(b):
            continue
        print(
            "owner",
            owner,
            "n",
            len(b),
            "infer",
            np.percentile(b.infer, [50, 95, 99, 100]),
            "tick",
            np.percentile(b.total, [50, 95, 99, 100]),
            "overdue",
            (b.total >= 5000).sum(),
        )
        c = b[(b.mode == 2) & (b.key == 0)]
        if len(c):
            print(
                "steady",
                len(c),
                "pitch",
                np.mean(c.pitch**2) ** 0.5,
                "speed",
                np.mean(c.v**2) ** 0.5,
                "I",
                np.mean((c.liq**2 + c.riq**2) * 0.5) ** 0.5,
            )
    idx = np.where(
        (a.owner[:-1] > 0)
        & (a.mode[:-1] > 0)
        & (a.mode[1:] > 0)
        & (np.diff(a.seq) == 1)
    )[0]
    if len(idx):
        print(
            "adoption error (two channels)",
            np.max(abs(a.act_l[idx] + a.lreq[idx + 1])),
            np.max(abs(a.act_r[idx] - a.rreq[idx + 1])),
        )
    for s in np.where((a.mode == 1) & (np.roll(a.mode, 1) != 1))[0]:
        print("start", a.seq[s], a.pitch[s], a.owner[s])
    for s in np.where((a.seq > 0) & (a.mode == 0) & (np.roll(a.mode, 1) == 2))[0]:
        print("stop", a.seq[s], a.pitch[s], a.lreq[s], a.rreq[s])
    return a


if __name__ == "__main__":
    check(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "")
