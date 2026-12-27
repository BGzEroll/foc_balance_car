"""按 MCU 序号配对，方向统一到车体坐标。缺口不纳入逐拍核对。"""

import re
import sys

import numpy as np

from audit_actor import reconstruct
from board_check import board
from export import python_act
from sim import out


def read(path):
    a = np.fromfile(path / "live/data.bin", board).view(np.recarray)
    events = (path / "live/events.log").read_bytes().decode(errors="replace")
    switch = [(0, 1)]
    switch += [(int(k), int(v)) for k, v in re.findall(r" (\d+) NET (\d+)", events)]
    ids = np.searchsorted([k for k, v in switch], a.seq, side="right") - 1
    net = np.array([v for k, v in switch])[ids]
    return a, events, net


def check(path):
    a, events, net = read(path)
    print("frames", len(a), "gaps", int(np.diff(a.seq).sum()) - len(a) + 1)
    slot = 1
    for line in events.splitlines():
        if " NET " in line:
            slot = int(line.split()[-1])
        if " VECTOR 0 " in line:
            v = np.load(path / f"vectors{slot}.npz")
            pred = []
        if " VECTOR " in line:
            pred.append([float(x) for x in line.split()[-2:]])
            if len(pred) == 96:
                print(
                    "VECTOR",
                    slot,
                    "py/cpp",
                    *(np.max(abs(v[k] - pred)) for k in ["python", "cpp"]),
                )
    for k in (3, 4):
        b = np.array(
            [r.split()[-4:] for r in events.splitlines() if f" WIDE {k} " in r], float
        )
        if len(b):
            y = np.load(path / f"vectors{k}.npz")["python"]
            print(
                "WIDE",
                k,
                len(b),
                np.max(abs(y[b[:, 0].astype(int)] - b[:, 1:3])),
                np.percentile(b[:, -1], [50, 95, 99, 100]),
            )
    for j in range(3):
        b = a[(a.owner == j) & (a.infer > 0)]
        if len(b):
            print(
                j,
                len(b),
                np.percentile(b.infer, [50, 95, 99, 100]),
                np.percentile(b.total, [50, 95, 99, 100]),
                sum(b.total >= 5000),
            )
    starts = np.where((a.owner > 0) & (np.roll(a.owner, 1) == 0))[0]
    for i in starts:
        end = np.flatnonzero(a.owner[i:] == 0)
        b = a[i : i + end[0]] if len(end) else a[i:]
        cut = np.flatnonzero(np.diff(b.seq) != 1)
        u = b[: cut[0] + 1] if len(cut) else b
        p = np.load(path / f"vectors{net[i]}.npz")["weights"]
        err = np.max(
            abs(python_act(p, reconstruct(u)) - np.column_stack((u.act_l, u.act_r)))
        )
        ok = np.diff(b.seq) == 1
        diff = np.stack([b.act_l[:-1] + b.lreq[1:], b.act_r[:-1] - b.rreq[1:]])[:, ok]
        print(
            "owner",
            b.owner[0],
            "net",
            net[i],
            b.seq[0],
            len(b),
            "prefix",
            len(u),
            "parity",
            err,
            "next",
            np.max(abs(diff), initial=0),
            "peak",
            max(abs(b.liq).max(), abs(b.riq).max()),
        )
    return a, net


if __name__ == "__main__":
    check(out / sys.argv[1])
