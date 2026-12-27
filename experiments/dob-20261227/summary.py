"""同请求、不同请求等电流、量化与近零的补充表。"""

import numpy as np

from aggregate import getrows, mean
from metrics import read, root, save, speed, step


def summarize():
    p = getrows("pulses")
    grouped = []
    for wave in (6, 16):
        for gain in ("0.0", "0.25", "0.65"):
            trials = [
                x
                for x in p
                if int(x["wave"]) == wave
                and x["k"] == gain
                and (
                    x["batch"] == "q6"
                    or (x["batch"] == "q4" and x["name"].startswith("u") and x["name"][2] in "012")
                    or x["batch"] == "q8"
                    or wave == 16
                    and abs(float(x["request"]) - [0.10, 0.15, 0.20][int(x["name"].split("_")[1])]) < 0.0015
                )
            ]
            for amp in sorted({round(float(x["request"]), 2) for x in trials}):
                for side in ("l", "r", "both"):
                    for sign in (1, -1, 0):
                        g = [
                            x
                            for x in trials
                            if abs(float(x["request"]) - amp) < 0.002
                            and (not sign or float(x["sign"]) == sign)
                            and side in (x["wheel"], "both")
                        ]
                        if not g:
                            continue
                        moved = [x for x in g if int(x["success"])]
                        blocked = [x for x in g if float(x["still"]) <= 2.01 * step]
                        grouped.append(
                            {
                                "wave": wave,
                                "gain": gain,
                                "request": amp,
                                "wheel": side,
                                "sign": sign,
                                "n": len(g),
                                "success": len(moved),
                                "delay": mean(moved, "delay"),
                                "peak": mean(g, "peak"),
                                "rms": mean(g, "rms"),
                                "jump": mean(g, "jump"),
                                "nearly_still": len(blocked),
                                "still_iq": mean(blocked, "actual"),
                                "still_dist": mean(blocked, "dist"),
                            }
                        )
    save(root / "levels.csv", grouped)
    rows = []
    for f in sorted(root.glob("data/q4/*near*.npz")):
        for m, t, te, a, x in read(f):
            end = 0.16 if m["wave"] == 10 else 0.18
            select = (t > end + 0.002) & (t < end + 0.035)
            sign = np.sign(m["amp"])
            rows.append(
                {
                    "case": m["name"],
                    "j": m["wave"],
                    "k": m["k"],
                    "limit": m["limit"],
                    "side": m["wheel"],
                    "off_iq": sign * x["iq"][select].mean(),
                    "off_peak": max(abs(x["comp"][select])),
                    "off_travel": np.ptp(a[select]),
                }
            )
    save(root / "zero.csv", rows)
    rows = []
    for f in sorted([*root.glob("data/q6/v*.npz"), *root.glob("data/q7/round*.npz")]):
        for m, t, te, a, x in read(f):
            da = np.diff(x["raw"].astype(int))
            spans = np.diff(te[np.flatnonzero(da != 0) + 1])
            if len(spans):
                rows.append(
                    dict(
                        test=f.stem,
                        side=m["wheel"],
                        amp=m["amp"],
                        gain=m["k"],
                        turns=(a[-1] - a[0]) / (2 * np.pi),
                        resolution=np.median(np.diff(te)),
                        expected=step / abs(m["amp"]),
                        gap50=np.median(spans),
                        gap95=np.percentile(spans, 95),
                        gap_max=spans.max(),
                        **speed(m, t, te, a, x),
                    )
                )
    save(root / "quantization.csv", rows)
    rows = []
    for f in sorted(root.glob("data/q8/hold*.npz")) + sorted(root.glob("data/q8/history.npz")):
        for m, t, te, a, x in read(f):
            for j in range(round(m["ms"] / 250)):
                sel = (t > 0.25 * j + 0.18) & (t < 0.25 * (j + 1) - 0.005)
                rows.append(
                    dict(
                        case=f.stem,
                        k=m["k"],
                        side=m["wheel"],
                        j=j,
                        n=sum(sel),
                        range_counts=np.ptp(a[sel]) / step,
                        **{key: x[key][sel].mean() for key in ["req", "iq", "dist", "comp", "ref", "speed"]},
                    )
                )
    save(root / "hold.csv", rows)


if __name__ == "__main__":
    summarize()
