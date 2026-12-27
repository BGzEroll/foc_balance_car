"""按连续 MCU 序号和命令边沿切段，不将序列缺口计为过零。"""

import csv
import sys
from pathlib import Path

from logs import np, read

a = read(sys.argv[1])


def rms(v):
    return np.sqrt(np.mean(v * v))


def groups(x):
    return np.split(x, np.where(np.diff(x) > 1)[0] + 1)


def wr(name, rows):
    with Path(name + ".csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


print("frames", len(a))
for start in np.where((a.mode[1:] == 2) & (a.mode[:-1] == 1))[0] + 1:
    b = a[:start]
    i = np.where(b.mode == 0)[0][-1]
    j = start + np.where(a.mode[start:] == 0)[0][0]
    print(
        "lift",
        a.seq[i],
        a.pitch[i],
        (a.us[start - 1] - a.us[i]) / 1e3,
        a.pitch[start - 1],
        a.v[start - 1],
        -a.lreq[start],
        a.rreq[start],
        (a.us[j] - a.us[start]) / 1e6,
        "exit",
        a.lcomp[j + 1],
        a.rcomp[j + 1],
    )
for side in "lr":
    mask = a.mode == 2
    r = a[side + "req"]
    zero = (r == 0) & mask
    print(
        side,
        mask.sum(),
        zero.sum(),
        ((abs(r) < 0.001) & ~zero & mask).sum(),
        ((r[1:] * r[:-1] < 0) & mask[1:] & mask[:-1] & (np.diff(a.seq) == 1)).sum(),
        np.max(abs(a[side + "dist"][zero]), initial=0),
    )
runs = []
for idx, k in enumerate(groups(np.where(a.key == 109)[0])):
    b = a[k]
    assert len(b) == 1300 and np.all(np.diff(b.seq) == 1)
    move = abs(b.forward) > 0.06
    stop = np.arange(len(b)) >= 1100
    iq = np.column_stack([b.liq, b.riq])
    req = np.column_stack([b.lreq, b.rreq])
    brake = np.mean([abs(b.x[j + 80] - b.x[j]) for j in [420, 730]])
    runs.append(
        {
            "group": "ABBA"[idx] if idx < 4 else "BA"[idx - 4],
            "start": int(b.seq[0]),
            "vbus": b.volt.mean(),
            "pitch_rms": rms(b.pitch),
            "speed_err": rms((b.v - b.forward)[move]),
            "speed_ripple": np.std((b.v - b.forward)[move]),
            "stop_pp": np.ptp(b.x[stop]),
            "brake": brake,
            "stall_ms": 5
            * ((abs(b.v) < 0.01) & (abs(b.forward) == np.float32(0.048))).sum(),
            "yaw_err": rms(b.yr - b.turn),
            "req_rms": rms(req),
            "iq_rms": rms(iq),
            "peak": abs(iq).max(),
        }
    )
wr("paired", runs)
for g in "AB":
    print(
        g,
        {
            x: round(float(np.mean([r[x] for r in runs if r["group"] == g])), 5)
            for x in list(runs[0])[2:]
        },
    )
z = []
for idx, k in enumerate(groups(np.where(a.key == 122)[0])):
    b = a[k]
    b = b[1:]
    if len(b) != 320:
        print("incomplete pulse", b.seq[0], len(b))
        continue
    for side, start in [("l", 18), ("r", 30)]:
        for j in range(4):
            q = b[80 * j : 80 * j + 80]
            r = q[side + "req"]
            m = q[side + "iq"]
            c = q[side + "comp"]
            assert (r[start:] == 0).all()
            z.append(
                {
                    "group": "ABBAAB"[idx],
                    "seq": int(q.seq[0]),
                    "side": side,
                    "amp": r[0],
                    "on": rms(m[5:start]),
                    "off": rms(m[start : start + 7]),
                    "comp": rms(c[start : start + 7]),
                    "late": rms(m[-20:]),
                    "travel": np.ptp(q.x),
                }
            )
wr("zero", z)
for g in "AB":
    print(g, {x: np.mean([r[x] for r in z if r["group"] == g]) for x in list(z[0])[4:]})
print("max exit", abs(a.lcomp[(a.mode == 0) & (a.lreq == 0)]).max())
