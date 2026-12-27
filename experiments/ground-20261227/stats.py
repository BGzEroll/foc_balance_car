"""RUN 的时钟来自 MCU。每段排除接管后前 3 s，取 still_ms 结束前。"""

from pathlib import Path

import numpy as np


def rms(x):
    return np.sqrt((x**2).mean(axis=0))


for p in sorted(Path(__file__).parent.glob("*.log")):
    n = 0
    for line in p.read_text().splitlines()[1:]:
        t, _, msg = line.partition(" ")
        if msg.startswith("> RUN "):
            end = int(msg.split()[2])
            data = []
            n += 1
        elif n and msg[0:1].isdigit() and msg.count(",") == 17:
            data.append(list(map(float, msg.split(","))))
        elif n and msg.startswith("END ") and msg not in ("END stopped", "END aborted"):
            print(p.stem, n, msg, len(data))
            if not data:
                continue
            a = np.array(data)
            print(
                "ms/max speed/max travel/sat",
                a[-1, 0],
                abs(a[:, 4]).max(),
                abs(a[:, 5]).max(),
                a[:, 17].sum(),
            )
            b = a[(a[:, 0] >= 3000) & (a[:, 0] < end)]
            if len(b):
                print(
                    "n/pitch mean,rms/speed rms/travel pp/yaw pp",
                    len(b),
                    b[:, 6].mean(),
                    rms(b[:, 6]),
                    rms(b[:, 4]),
                    np.ptp(b[:, 5]),
                    np.ptp(b[:, 7]),
                )
                print(
                    "command/iq RMS,peak",
                    rms(b[:, 11:15]),
                    abs(b[:, 11:15]).max(axis=0),
                )

    for j, segment in enumerate(p.read_text().split("> RUN ")[1:], 1):
        rows = [
            l.split()[2:]
            for l in segment.splitlines()
            if " ROW " in l and "task_wdt" not in l and len(l.split()) == 27
        ]
        if not rows:
            continue
        r = np.array(rows, dtype=float)
        a = r[r[:, 3] == 1]
        b = r[r[:, 3] == 2]
        print(
            p.stem,
            j,
            "lift n, peak speed, peak pitch rate, travel",
            len(a),
            abs(a[:, 6]).max(),
            abs(a[:, 5]).max(),
            a[-1, 7] - a[0, 7],
        )
        if len(b):
            print(
                "capture ms / pitch / rate / v / left / right",
                (b[0, 0] - a[0, 0]) / 1e3,
                b[0, [4, 5, 6, 8, 9]],
            )
            print(
                "first 2s Vbus min / Iq peak / sat ctrl",
                r[:, 10].min(),
                abs(r[:, [15, 22]]).max(axis=0),
                (abs(b[:, 8:10]) >= 4).any(axis=1).sum(),
            )
            i = b[b[:, 0] > b[0, 0] + 1e6]
            if len(i):
                print("second s comp/id/iq RMS", rms(i[:, [13, 20, 16, 23, 15, 22]]))
        pairs = np.where(np.diff(r[:, 0]) < 7500)[0]
        ref = r[pairs + 1][:, [14, 21]]
        comp = r[pairs + 1][:, [13, 20]]
        req = r[pairs][:, [8, 9]] * [-1, 1]
        print("max abs(ref-req-comp)", abs(ref - req - comp).max(axis=0))
