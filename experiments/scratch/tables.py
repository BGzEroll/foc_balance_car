"""只依赖 NumPy 和归档表。所有速度跟踪均保留原时序，不为计算增益移相。"""

import csv
from pathlib import Path

import numpy as np

dest = Path("results")


def load(name):
    p = dest / (name + ".csv")
    if not p.exists():
        p = dest / (name + ".csv.gz")
    import gzip

    with gzip.open(p, "rt") if p.suffix == ".gz" else p.open() as f:
        cols = f.readline().strip().split(",")
    types = [
        "U32"
        if c
        in "job type batch policy model name key case status kind other axis group".split()
        and not (c == "axis" and name in ("sine", "response"))
        else "i8"
        if c
        in "j trial event stage axis valid quiet confirmed control missed restart numerical continuous seq close".split()
        else "f8"
        for c in cols
    ]
    return np.genfromtxt(
        p, skip_header=1, delimiter=",", dtype=list(zip(cols, types))
    ).view(np.recarray)


def save(key, rows):
    with (dest / (key + ".csv")).open("w") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def avg(x):
    return np.mean(x) if len(x) else np.nan


def med(x):
    return np.median(x) if len(x) else np.nan


def sim():
    a = load("overview")
    b = load("drive")
    p = load("counterfactual")
    s = load("sine")
    summary = []
    axes = []
    freq = []
    crawl = []
    for name in np.unique(a.name):
        y = a[a.name == name]
        ok = y.status == "time"
        d = b[b.name == name]
        c = d[np.char.startswith(d.case, "crawl")]
        u = p[(p.policy == name) & ~np.isin(p.case, ["drive", "turn"])]
        m = u[u.confirmed == 1]
        summary.append(
            dict(
                model=name,
                done=sum(ok),
                foreign=sum(ok & (y.trial >= 4)),
                start=sum(ok & np.char.startswith(y.case, "start")),
                switch=sum(ok & (y.case == "switch")),
                numerical=sum(y.numerical),
                stable_speed=sum(c.continuous),
                steady_v_error=avg(c.v_rms),
                quiet_v=avg(y.tail[y.case == "quiet"]),
                pulse=len(u),
                quiet=sum(u.quiet),
                control=sum(u.control),
                confirmed=len(m),
                miss=sum(m.missed),
                restart=sum(m.restart),
                back=sum(m.reversals > 0),
            )
        )
        for v in sorted(set(abs(c.f))):
            z = c[abs(c.f) == v]
            crawl.append(
                dict(
                    model=name,
                    speed=v,
                    n=len(z),
                    success=sum(z.continuous),
                    forward=avg(z.v_mean[z.f > 0]),
                    reverse=avg(z.v_mean[z.f < 0]),
                    ripple=avg(z.v_ripple),
                    yaw=avg(z.yaw_ripple),
                    stop=avg(z.stop_frac),
                    order14=avg(z.order14[np.isfinite(z.order14)]),
                )
            )
        for k in range(5):
            x, y, z = [d[d.case == f"axis{k}_{mode}"] for mode in ("v", "w", "both")]
            ids = sorted(set(x.j) & set(y.j) & set(z.j))
            if not ids:
                continue
            x, y, z = [u[np.isin(u.j, ids)] for u in (x, y, z)]
            axes.append(
                dict(
                    model=name,
                    v=abs(z.f[0]),
                    yaw=abs(z.w[0]),
                    n=len(z),
                    gain_v=avg(z.v_gain),
                    gain_w=avg(z.yaw_gain),
                    delta_gain_v=avg(z.v_gain - x.v_gain),
                    delta_gain_w=avg(z.yaw_gain - y.yaw_gain),
                    extra_error_v=avg(z.v_rms - x.v_rms),
                    extra_error_w=avg(z.yaw_rms - y.yaw_rms),
                    curvature=avg(z.curvature),
                    held_v=avg(z.v_mean / z.f),
                    held_w=avg(z.yaw_mean / z.w),
                )
            )
        for axis in (0, 1):
            for hz in [0.25, 0.5, 1, 2, 3]:
                t = s[(s.name == name) & (s.axis == axis) & (s.hz == hz)]
                if len(t):
                    freq.append(
                        dict(
                            model=name,
                            axis=axis,
                            hz=hz,
                            n=len(t),
                            mag=avg(t.mag),
                            phase=np.angle(
                                avg(np.exp(1j * np.deg2rad(t.phase))), deg=True
                            ),
                            cross=avg(t.cross),
                        )
                    )
    for key, data in [
        ("sim", summary),
        ("axes", axes),
        ("response", freq),
        ("crawl", crawl),
    ]:
        save(key, data)


def ground():
    a = load("motions")
    p = load("paired")
    i = load("idle")
    rows = []
    pairs = []
    for name in np.unique(a.policy):
        b = a[a.policy == name]
        idle = i[i.policy == name]
        for key in [
            "straight",
            "turn",
            "both",
            "fast",
            "other",
            ".005",
            ".01",
            ".015",
            ".028",
            ".04",
            ".052",
        ]:
            mask = dict(
                straight=(abs(b.v) == 0.065),
                turn=(abs(b.w) == 0.32),
                both=(abs(b.v) == 0.078),
                fast=(abs(b.v) == 0.13),
                other=(abs(b.v) == 0.09),
            )
            t = b[mask[key] if key in mask else (abs(b.v) == float(key)) & (b.n >= 300)]
            if len(t):
                rows.append(
                    dict(
                        model=name,
                        case=key,
                        n=len(t),
                        valid=sum(t.valid),
                        continuous=sum(t.continuous),
                        gain=avg(t.gain),
                        yaw_gain=avg(t.turn_gain),
                        final_gain=avg(t.final_gain),
                        v_sd=avg(t.ripple),
                        yaw_sd=avg(t.yaw_ripple),
                        delay=med(t.delay[np.isfinite(t.delay)]),
                        half=sum(np.isfinite(t.delay)),
                        brake=med(t.max_d),
                        extra=med(t.extra),
                        miss=sum(t.missed),
                        restart=sum(t.restart),
                        current_cost=avg(t.iq2),
                    )
                )
        for kind in ["command", "pulse"]:
            t = p[(p.other == name) & (p.kind == kind) & (p.axis == "long")]
            if not len(t):
                continue
            r = t[t.close == 1]
            pairs.append(
                dict(
                    model=name,
                    kind=kind,
                    n=len(t),
                    extra=med(t.extra),
                    ref=med(t.other_extra),
                    close=len(r),
                    matched=med(r.extra),
                    other_matched=med(r.other_extra),
                    miss=sum(r.miss),
                    ref_miss=sum(r.other_miss),
                )
            )
        print(
            name,
            "idle",
            len(idle),
            round(sum(idle.seconds), 1),
            np.round(
                [
                    med(idle.v),
                    med(idle.rate),
                    med(idle.yaw),
                    med(idle.span),
                    max(idle.span),
                ],
                5,
            ),
        )
    save("tracking", rows)
    save("match", pairs)


if __name__ == "__main__":
    sim()
    ground()
