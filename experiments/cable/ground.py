"""实车窗口截断、丢帧和停稳判据，俯视相机仅作方向与粗位移复核。"""

import sys

from read import read

from engine import np, out
from metrics import braking, first, rms, write

codes = "LRUVXYZM"


def events(name, codes=codes, track="track.csv", catch=False):
    a = read(name)
    a = a[np.flatnonzero(a.mode == 1)[0] :]
    lines = (out / name / "live/events.log").read_text(errors="ignore").splitlines()
    clock = {
        int(s.split()[1]): float(s.split()[0])
        for s in lines
        if len(s.split()) == 4 and s.split()[2] == ">" and s.split()[3] in codes
    }
    assert len(clock) == np.sum(
        (a.forward != 0)
        & (np.roll(a.forward, 1) == 0)
        & np.isin(a.key, list(codes.encode()))
    ), name
    pts = np.loadtxt(out / track, skiprows=1, delimiter=",")
    for i in np.flatnonzero(
        (a.forward != 0)
        & (np.roll(a.forward, 1) == 0)
        & np.isin(a.key, list(codes.encode()))
    ):
        key = chr(a.key[i])
        length = next(
            n
            for keys, n in [
                ("LR", 220),
                ("UV", 120),
                ("XY", 118),
                ("ZM", 200),
                ("AB", 560),
                ("FJ", 360),
                ("OS", 160),
            ]
            if key in keys
        )
        start = int(a.seq[i])
        end = start + length
        b = a[(a.seq >= start) & (a.seq < end)]
        if not len(b):
            continue
        isign = 1 if b.forward[-1] > 0 else -1
        begin = next((clock[k] for k in clock if 80 <= start - k <= 90), np.nan)

        def pixel(t):
            f = pts[abs(pts[:, 0] - begin - t) < 0.18]
            return np.nanmedian(f[:, 1]) if len(f) else np.nan

        for n in (320, 600, 1000, 1600):
            z = a[(a.seq >= end) & (a.seq < end + n)]
            complete = (
                len(z) == n
                and len(b) == length
                and (z.key == ord(key)).all()
                and (z.mode == 2).all()
                and (b.mode == 2).all()
                and not z.forward.any()
                and not z.turn.any()
            )
            reason = (
                "ok"
                if complete
                else "truncated"
                if len(z) < n and (not len(z) or z.seq[-1] < end + n - 1)
                else "interrupted"
                if (z.key != ord(key)).any() or (z.mode != 2).any() or z.forward.any()
                else "gap"
            )
            row = dict(
                batch=name,
                slot=int(a.net[i]),
                seq=start,
                key=key,
                n=n,
                sign=isign,
                status=reason,
                missing=length + n - len(z) - len(b),
                px0=pixel(0.32),
                px1=pixel(0.4 + length * 0.005),
                px2=pixel(0.4 + (n + length) * 0.005 - 0.2),
                heading=b.yaw[0],
                volt=b.volt.mean(),
            )
            if complete:
                v = b.forward
                w = b.turn
                # 对照固件的独立位置捕获，按实测时序重建，左边沿包含收杆前 80 ms。
                ok = (abs(z.v) < 0.055) & (abs(z.rate) < 0.28)
                if name in ("cableC", "cableD", "repeat") or catch:
                    prior = np.r_[b.v[-16:], z.v[:-16]]
                    ok |= (
                        (abs(z.v) < 0.2)
                        & (abs(z.v - prior) < 0.032)
                        & (abs(z.rate) < 0.32)
                    )
                holds = np.flatnonzero(
                    np.convolve(ok.astype(int), np.ones(10), "valid") == 10
                )
                capture = (
                    0 if name == "cable0" else holds[0] + 9 if len(holds) else None
                )
                row.update(
                    anchor_s=capture * 0.005 if capture is not None else np.nan,
                    anchor_dx=(z.x[capture] - z.x[0]) * isign
                    if capture is not None
                    else np.nan,
                    initial_px_motion=isign * (row["px1"] - row["px0"]),
                    gain=v @ b.v / (v @ v),
                    yaw_gain=w @ b.yr / (w @ w) if w @ w else np.nan,
                    cmd=v[-1],
                    last05=b.v[-100:].mean(),
                    last03=b.v[-60:].mean(),
                    ripple=b.v[-100:].std(),
                    v_err=rms(v - b.v),
                    yaw_err=rms(w - b.yr),
                    pre=(b.ul[-1] + b.ur[-1]) / 2,
                    preiq=(b.riq[-1] - b.liq[-1]) / 2,
                    dt=np.diff(z.us).mean(),
                    t50=first(np.sign(v[0]) * b.v > 0.5 * abs(v[0])),
                    moved=int(
                        np.ptp(b.x) > 0.0005
                        and max(abs(b.v)) > 0.0025
                        and np.ptp(b.rate) > 0.012
                    ),
                    **braking(
                        z.x,
                        z.v,
                        z.yr,
                        z.rate,
                        (z.ul + z.ur) / 2,
                        (z.riq - z.liq) / 2,
                        isign,
                    ),
                )
            yield row


def show(names):
    rows = []
    for name in names:
        a = list(events(name))
        rows.extend(a)
        for r in a:
            if r["n"] != 600:
                continue
            print(
                name,
                r["seq"],
                r["key"],
                r["status"],
                *np.round(
                    [
                        r.get(k, np.nan)
                        for k in (
                            "gain",
                            "v0",
                            "brake",
                            "back",
                            "net",
                            "strict",
                            "tail",
                            "peak",
                            "px0",
                            "px1",
                            "px2",
                        )
                    ],
                    3,
                ),
            )
    write("results/ground.csv", rows)


if __name__ == "__main__":
    show(sys.argv[1:])
