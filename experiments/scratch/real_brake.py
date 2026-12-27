"""使用 MCU 实报指令和时间戳划窗，保留失败或丢帧。"""

import sys
from pathlib import Path

import numpy as np

from bench import wr
from read import read
from tracks import shapes


def rms(a):
    return np.mean(a**2) ** 0.5


def roadtest(name):
    a = read(name)
    starts = np.flatnonzero(a.key != np.roll(a.key, 1))
    for i in starts:
        for key, offset, u in shapes():
            if ord(key) != a.key[i]:
                continue
            trigger = int(a.seq[i]) + offset
            if trigger > a.seq[-1]:
                continue
            k = np.flatnonzero(np.any(u != 0, 1))
            start = trigger + k[0]
            end = trigger + k[-1] + 1
            if a.key[min(len(a) - 1, np.searchsorted(a.seq, start))] != ord(key):
                continue
            b = a[(a.seq >= start - 30) & (a.seq < end + 320)]
            row = dict(
                batch=name,
                net=a.net[i],
                seq=start,
                key=key,
                offset=offset,
                missing=end - start + 350 - len(b),
                active=int(np.all(b.mode == 2)),
                complete=0,
            )
            refs = u[k[0] : k[-1] + 1]
            if row["missing"] or not row["active"] or not np.all(b.key == ord(key)):
                yield row
                continue
            v = b[30:-320]
            z = b[-320:]
            before = b[:30]
            if not np.allclose(np.column_stack((v.forward, v.turn)), refs, atol=1e-6):
                yield row
                continue
            x = z.x - z.x[0]
            t = (z.us - z.us[0]) * 1e-6
            ok = (abs(z.v) < 0.03) & (abs(z.yr) < 0.1)
            stable = np.flatnonzero(
                np.convolve(ok.astype(int), np.ones(60), "valid") == 60
            )
            f, w = v.forward, v.turn
            j = np.argmax(abs(f))
            sign = np.sign(f[j])
            lead = np.flatnonzero(v.v * sign > 0.5 * abs(f[j]))
            a0 = (int(v.us[lead[0]]) - int(v.us[0])) * 1e-6 if len(lead) else np.nan
            d = np.diff(np.r_[0, x.reshape(-1, 10).mean(1)])
            row.update(
                complete=1,
                target=max(abs(f)),
                dir=sign,
                mean=sign * v.v.mean(),
                gain=f @ v.v / (f @ f),
                err=rms(f - v.v),
                wgain=w @ v.yr / (w @ w) if w @ w else np.nan,
                werr=rms(w - v.yr),
                half=a0,
                v0=abs(z.v[0]),
                signed_v0=sign * z.v[0],
                peak=max(abs(z.v)),
                before=rms(before.v),
                brake=max(abs(x)),
                net_m=x[-1],
                extra=sum(abs(d)) - abs(sum(d)),
                settle=t[stable[0]] if len(stable) else np.nan,
                tail=rms(z.v[-80:]),
                rate=rms(z.rate[-80:]),
                voltage=v.volt.mean(),
                dt=max(b.dt),
                iq=rms(np.stack((v.liq, v.riq))),
            )
            yield row


def rises(name):
    a = read(name)
    for i in np.flatnonzero((a.mode == 1) & (np.roll(a.mode, 1) != 1)):
        b = a[i : i + 400]
        if not len(b):
            continue
        stopped = np.flatnonzero(b.mode == 0)
        if len(stopped):
            b = b[: stopped[0]]
        active = np.flatnonzero(b.mode == 2)
        yield dict(
            batch=name,
            net=b.net[0],
            seq=b.seq[0],
            tilt=b.pitch[0],
            n=len(b),
            peak_rate=max(abs(b.rate)),
            overshoot=max(-np.sign(b.pitch[0]) * b.pitch),
            v_peak=max(abs(b.v)),
            span=np.ptp(b.x),
            capture=active[0] * 0.005 if len(active) else np.nan,
            end_tilt=b.pitch[-1],
            v_tail=rms(b.v[-60:]),
            voltage=b.volt.mean(),
        )


if __name__ == "__main__":
    for group, call in [("rise", rises), ("road", roadtest)]:
        rows = [r for n in sys.argv[1:] for r in call(n)]
        if not rows:
            continue
        rows.sort(key=lambda r: -len(r))
        wr(Path("results/brake") / (group + ".csv"), rows)
        print(group, len(rows))
