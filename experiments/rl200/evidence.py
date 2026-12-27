"""汇总板上控制时序、重启历史、单一来源和带符号的实际响应。"""

import csv

import numpy as np

from board_check import check
from sim import out


def rms(x):
    return np.mean(x**2) ** 0.5


def wr(name, rows):
    with open(name + ".csv", "w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


rows = []
timing = []
saved = {}
for label in ("actor731", "actor555"):
    path = out / label
    a = check(path, None)
    for j in range(3):
        b = a[(a.owner == j) & (a.infer > 0)]
        if not len(b):
            continue
        for field in ("infer", "total"):
            v = b[field]
            p = np.percentile(v, [50, 95, 99, 100])
            timing.append(
                {
                    "policy": label,
                    "owner": j,
                    "field": field,
                    "n": len(v),
                    "p50": p[0],
                    "p95": p[1],
                    "p99": p[2],
                    "maximum": p[3],
                    "late": sum(v > 5000),
                }
            )
    idx = np.flatnonzero((a.owner != 0) & (np.roll(a.owner, 1) == 0))
    for i, k in enumerate(idx):
        t = a[k : k + np.where(a.owner[k:] == 0)[0][0]]
        start = np.argmax(t.mode == 2)
        stop = t[-1]
        j = np.where(t.key == 109)[0][0]
        motion = t[t.key == 109]
        dw = t[0]["us"]
        seq = t[0]["seq"]
        q = motion.forward
        w = motion.turn
        quiet = t[
            (t.seq >= motion.seq[-1] + 60)
            & (t.seq < motion.seq[-1] + 340)
            & (t.key == 0)
        ]
        early = t[(t.seq >= seq) & (t.seq < seq + 2000)]
        v = motion.v
        speed = lambda pos, v=v, q=q: np.mean(v[q > 0.06] if pos else v[q < -0.06])
        fields = {
            "policy": label,
            "seq": seq,
            "owner": t.owner[0],
            "tilt": t.pitch[0],
            "capture_s": (t.us[start] - dw) * 1e-6,
            "duration": (stop.us - dw) * 1e-6,
            "received": len(t),
            "missing": int(stop.seq - seq + 1) - len(t),
            "first_10s_dx": early.x[-1] - early.x[0],
            "move_n": len(motion),
            "v_pos": speed(1),
            "v_neg": speed(0),
            "turn_pos": motion.yr[w > 0].mean(),
            "turn_neg": motion.yr[w < 0].mean(),
            "hold_n": len(quiet),
            "hold_speed": rms(quiet.v),
            "hold_pitch": rms(quiet.pitch),
            "hold_range": np.ptp(quiet.x),
            "real_iq_rms": rms(np.stack((t.liq, t.riq))),
            "peak": max(abs(t.liq).max(), abs(t.riq).max()),
            "vbus": t.volt.mean(),
            "max_adc_age_us": max(
                np.max(abs(t.us.astype("i8") - t.lus)),
                np.max(abs(t.us.astype("i8") - t.rus)),
            ),
        }
        rows.append(fields)
        saved[label + "_" + str(i)] = t
wr("board", rows)
wr("timing", timing)
np.savez_compressed("board.npz", **saved)
