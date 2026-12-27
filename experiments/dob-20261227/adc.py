"""保留所有转换值。50 码仅用于标注离群事件，未进入固件。"""

from itertools import groupby

import numpy as np

from metrics import rms, root, save
from window import duties, margins


def summary(x):
    out = abs(x - np.median(x)) >= 50
    seq = max((len(list(g)) for y, g in groupby(out) if y), default=0)
    return {
        "n": len(x),
        "mean": x.mean(),
        "sd": x.std(),
        "pp": np.ptp(x),
        "p001": np.percentile(x, 0.1),
        "p999": np.percentile(x, 99.9),
        "events": sum(out),
        "streak": seq,
    }


def off(batch):
    rows = []
    for j in range(7):
        files = list(batch.glob(f"off*_{j}.npz"))
        if not files:
            continue
        x = np.concatenate([np.load(f)["adc"] for f in files]).astype(float)
        for col in range(5):
            for r in (0, 1):
                y = x[:, col, r]
                rows.append(
                    dict(
                        run=batch.name,
                        index=j,
                        ch=col,
                        second=r,
                        **summary(y),
                        difference=np.mean(y - x[:, col, 1]),
                        corr_bus=np.corrcoef(y, x[:, 4, 0])[0, 1],
                        corr_a=np.corrcoef(y, x[:, 0, 0])[0, 1],
                    )
                )
    return rows


def active(batch):
    rows = []
    events = []
    for group in ["zero", "move"]:
        for wheel in "lr":
            parts = []
            for f in sorted(batch.glob(group + "*.npz")):
                with np.load(f) as z:
                    parts.append((f.stem, z[wheel]))
            if not parts:
                continue
            x = np.concatenate([a for _, a in parts])
            for ch in "ab":
                y = x[ch].astype(float)
                err = np.concatenate(
                    [a[ch].astype(float) - np.r_[a[ch][0], a[ch][:-1]].astype(float) for _, a in parts]
                )
                rows.append(
                    dict(
                        run=batch.name,
                        group=group,
                        wheel=wheel,
                        ch=ch,
                        **summary(y if group == "zero" else err),
                        iq_rms=rms(x["iq"].astype(float)),
                        id_rms=rms(x["id"].astype(float)),
                        phase=np.median(x["phase"]),
                        corr_bus=np.corrcoef(err, x["bus"])[0, 1],
                        corr_ab=np.corrcoef(x["a"], x["b"])[0, 1],
                    )
                )
                for label, a in parts:
                    raw = a[ch].astype(float)
                    z = raw - np.median(raw) if group == "zero" else raw - np.r_[raw[0], raw[:-1]]
                    for j in np.where(abs(z) >= 50)[0]:
                        sub = a[j : j + 60]
                        events.append(
                            {
                                "run": batch.name,
                                "test": label,
                                "wheel": wheel,
                                "ch": ch,
                                "j": j,
                                "value": raw[j],
                                "delta": z[j],
                                "other": a["a" if ch == "b" else "b"][j],
                                "bus": a["bus"][j],
                                "phase": a["phase"][j],
                                "first": int((a["da"][j] >= a["db"][j]) == (ch == "a")),
                                "edge": int(a["phase"][j]) - int(a["d" + ch][j]),
                                "id": a["id"][j],
                                "iq": a["iq"][j],
                                "dist": a["dist"][j],
                                "peak_dist": max(abs(sub["dist"])),
                            }
                        )
    return rows, events


def windows(batch):
    rows = []
    for f in sorted(batch.glob("angle*.npz")):
        a = np.load(f)["win"]
        for i in range(2):
            x = a[i]
            da = x["da"].astype(int)
            db = x["db"].astype(int)
            start = x["start"].astype(int)
            m1, m2 = margins(
                np.maximum(da, db),
                np.minimum(da, db),
                start,
                x["mid"].astype(int) - start,
                x["end"].astype(int) - start,
            )
            label = f.stem
            mag = int(label.split("_")[1])
            angle = x["angle"].astype(int)
            expected = duties(mag * 0.001, (angle - 1) * np.pi / 360)
            rows.append(
                {
                    "run": batch.name,
                    "test": label,
                    "original": int(label[5]),
                    "magnitude": mag,
                    "side": i,
                    "n": len(x),
                    "angles": len(np.unique(angle)),
                    "max_diff": max(abs(expected[0] - da).max(), abs(expected[1] - db).max()),
                    "gaps": sum(((np.diff(x["seq"]) - 1) & 65535).astype(int)),
                    "lag": np.mean(start - x["plan"]),
                    "first": m1.min(),
                    "second": m2.min(),
                    "bad1": sum(m1 < 0),
                    "bad2": sum(m2 < 0),
                    "bad": sum((m1 < 0) | (m2 < 0)),
                    "p01": np.percentile(np.minimum(m1, m2), 1),
                }
            )
    return rows


if __name__ == "__main__":
    a = []
    b = []
    c = []
    d = []
    for batch in sorted((root / "data").glob("q*")):
        a.extend(off(batch))
        u, v = active(batch)
        b.extend(u)
        c.extend(v)
        d.extend(windows(batch))
    for file, rows in zip(["off", "on", "events", "map"], [a, b, c, d]):
        save(root / f"adc_{file}.csv", rows)
    for row in a:
        if row["ch"] == 1:
            print(
                *[
                    round(float(row[k]), 2)
                    for k in [
                        "index",
                        "second",
                        "sd",
                        "pp",
                        "events",
                        "streak",
                        "difference",
                        "corr_bus",
                        "corr_a",
                    ]
                ]
            )
    for row in d:
        if row["side"] == 0:
            print(row["test"], row["max_diff"], row["angles"], row["bad"], row["first"], row["second"])
