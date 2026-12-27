"""按 MCU 序号定位激励，保留拒动、断窗、前态已在运动的样本。"""

from pathlib import Path

import numpy as np

from bench import wr
from read import read
from return_test import fields, ground, rms
from road import events

results = Path("results")
names = ["fresh1", "fresh2", "fresh3"]


def policy(name, owner, slot):
    return "lqi" if owner == 0 else ["fit2", name, "mlp", "555"][slot]


def samples():
    rows = []
    lost = []
    examples = {}
    timeline = []
    for name in names:
        a = read(name)
        records = {int(x[2]): x for x in ground(name)}
        for i in np.flatnonzero(
            (a.key != np.roll(a.key, 1)) & np.isin(a.key, list(b"owWkKpPiIdDgGy"))
        ):
            key = chr(a.key[i])
            who = policy(name, a.owner[i], a.net[i])
            for j, (offset, n, f, w, l, r) in enumerate(events(key)):
                start = int(a.seq[i]) + offset
                b = a[np.searchsorted(a.seq, start) : np.searchsorted(a.seq, start + n)]
                if key == "o":
                    b = a[
                        np.searchsorted(a.seq, start) : np.searchsorted(a.seq, start)
                        + 100
                    ]
                if not len(b) or b.key[0] != ord(key):
                    continue
                if start not in records:
                    lost.append(
                        dict(
                            name=name,
                            policy=who,
                            key=key,
                            event=j,
                            seq=start,
                            received=len(b),
                            expected=n,
                            active=int(np.sum(b.mode == 2)),
                        )
                    )
                    continue
                assert np.allclose(
                    np.stack((b.forward, b.turn, b.pl, b.pr), 1), [f, w, l, r]
                )
                row = records[start]
                v = dict(zip(fields, row[10:]))
                kind = "control" if key == "o" else "pulse" if l or r else "command"
                pre = a[
                    np.searchsorted(a.seq, start - 40) : np.searchsorted(a.seq, start)
                ]
                quiet = (
                    rms(pre.v) < 0.009 and rms(pre.yr) < 0.045 and rms(pre.rate) < 0.09
                )
                gain = lambda x, y: np.mean(x) / y if y else np.nan
                delay = lambda x, y: (
                    np.argmax(x / y > 0.5) * 0.005
                    if y and np.any(x / y > 0.5)
                    else np.nan
                )
                tail = b[-min(200, n // 2) :]
                step = (tail.x[20:] - tail.x[:-20]) * np.sign(f)
                stop = np.mean(step < 0.0001) if f else np.nan
                speed = gain(tail.v, f)
                continuous = int(
                    bool(f) and n >= 300 and 0.55 <= speed <= 1.45 and stop < 0.10
                )
                channel = "yaw" if not f and (w or l * r < 0) else "long"
                state = dict(
                    batch=name,
                    policy=who,
                    key=key,
                    seq=start,
                    event=j,
                    kind=kind,
                    axis=channel,
                    quiet=int(quiet),
                    v=f,
                    w=w,
                    il=l,
                    ir=r,
                    n=n,
                    phase_l=b.al[0] % (2 * np.pi),
                    phase_r=b.ar[0] % (2 * np.pi),
                    volt=b.volt.mean(),
                    gain=gain(b.v, f),
                    turn_gain=gain(b.yr, w),
                    final_gain=speed,
                    mean_v=tail.v.mean(),
                    mean_w=tail.yr.mean(),
                    ripple=tail.v.std(),
                    yaw_ripple=tail.yr.std(),
                    stop_frac=stop,
                    continuous=continuous,
                    delay=delay(b.v, f),
                    yaw_delay=delay(b.yr, w),
                    peak_v=abs(b.v).max(),
                    peak_yaw=abs(b.yr).max(),
                    iq2=0.005 * np.sum(b.liq**2 + b.riq**2),
                    **v,
                )
                rows.append(state)
                tag = who + "_" + key + str(j)
                if (
                    key in ["p", "w", "k", "G", "y"]
                    and j in (0, 2, 4)
                    and tag not in examples
                ):
                    examples[tag] = a[
                        np.searchsorted(a.seq, start - 40) : np.searchsorted(
                            a.seq, start + n + 400
                        )
                    ]
        for b in np.split(
            a, np.flatnonzero((np.diff(a.mode) != 0) | (np.diff(a.seq) != 1)) + 1
        ):
            if b.mode[0] == 2 and len(b) >= 600:
                idle = (b.forward == 0) & (b.turn == 0) & (b.pl == 0) & (b.pr == 0)
                for part in np.split(b, np.flatnonzero(np.diff(idle)) + 1):
                    if (
                        len(part) < 1000
                        or part.forward[0]
                        or part.turn[0]
                        or part.pl[0]
                        or part.pr[0]
                    ):
                        continue
                    p = part[400:]
                    timeline.append(
                        dict(
                            batch=name,
                            policy=policy(name, b.owner[0], b.net[0]),
                            seq=p.seq[0],
                            seconds=len(p) * 0.005,
                            span=np.ptp(p.x),
                            v=rms(p.v),
                            rate=rms(p.rate),
                            yaw=rms(p.yr),
                            iq=rms(np.stack([p.liq, p.riq])),
                        )
                    )
    wr(results / "motions.csv", rows)
    wr(results / "censored.csv", lost)
    wr(results / "idle.csv", timeline)
    np.savez_compressed(results / "real.npz", **examples)
    return rows


def paired(rows):
    matches = []
    for who in ["lqi", "555", "fit2", "mlp", "fresh1", "fresh2"]:
        pool = [r for r in rows if r["policy"] == who and r["valid"]]
        for a in rows:
            if a["policy"] != "fresh3" or not a["valid"] or a["kind"] == "control":
                continue
            key = ["n", "v", "w", "il", "ir"]
            possible = [b for b in pool if all(a[k] == b[k] for k in key)]
            if not possible:
                continue

            def diff(b):
                if a["kind"] == "pulse":
                    return abs(a["amplitude"] - b["amplitude"]) / max(
                        a["amplitude"], b["amplitude"]
                    )
                return abs(a["v0"] - b["v0"]) / max(
                    0.01 if a["axis"] == "long" else 0.05, abs(a["v0"]), abs(b["v0"])
                )

            b = min(possible, key=diff)
            matches.append(
                dict(
                    other=who,
                    seq=a["seq"],
                    batch=b["batch"],
                    ref=b["seq"],
                    kind=a["kind"],
                    axis=a["axis"],
                    delta=diff(b),
                    close=int(diff(b) <= 0.35),
                    extra=a["extra"],
                    other_extra=b["extra"],
                    stop=a["stop"],
                    other_stop=b["stop"],
                    miss=a["missed"],
                    other_miss=b["missed"],
                )
            )
            pool.remove(b)
    wr(results / "paired.csv", matches)


def summary(rows):
    table = []
    for who in ["lqi", "555", "fit2", "mlp", *names]:
        for kind in ["control", "command", "pulse"]:
            for axis in ["all", "long", "yaw"]:
                data = [
                    r
                    for r in rows
                    if r["policy"] == who
                    and r["kind"] == kind
                    and (axis == "all" or r["axis"] == axis)
                ]
                if not data:
                    continue
                good = [r for r in data if r["valid"]]
                total = lambda k: sum(r[k] for r in good)
                med = lambda k: (
                    np.median([r[k] for r in good if np.isfinite(r[k])])
                    if (k != "extra" or axis != "all")
                    and any(np.isfinite(r[k]) for r in good)
                    else np.nan
                )
                table.append(
                    dict(
                        policy=who,
                        kind=kind,
                        axis=axis,
                        n=len(data),
                        valid=len(good),
                        quiet=sum(r["quiet"] for r in data),
                        quiet_valid=total("quiet"),
                        back=sum(r["reversals"] > 0 for r in good),
                        miss=total("missed"),
                        restart=total("restart"),
                        **{
                            k: med(k)
                            for k in "extra stop v_rms rate_rms yaw_rms decay gain turn_gain".split()
                        },
                    )
                )
    wr(results / "summary.csv", table)


if __name__ == "__main__":
    rows = samples()
    paired(rows)
    summary(rows)
