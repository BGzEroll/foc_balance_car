"""仅按 MCU 时间和完整序号计算实车对照，不用主机时间补帧。"""

import sys
from pathlib import Path

import numpy as np

from bench import wr
from read import read
from real_brake import rms

dest = Path("results/brake")


def record(names):
    stop = []
    spectra = []
    stats = []
    clips = {}
    for name in names:
        a = read(name)
        for slot in np.unique(a.net[a.owner == 2]):
            mask = (a.net == slot) & (a.owner == 2)
            net = a[mask]
            p = net[net.mode == 2]
            if len(p) == 0:
                continue
            stats.append(
                dict(
                    batch=name,
                    slot=slot,
                    n=len(net),
                    active=len(p),
                    gap=int(np.sum(np.diff(a.seq)[1:][mask[1:-1]] != 1)),
                    dt=max(net.dt),
                    p50=np.median(net.total),
                    p95=np.percentile(net.total, 95),
                    p99=np.percentile(net.total, 99),
                    worst=max(net.total),
                    over=sum(net.total >= 5000),
                    voltage_min=min(net.volt),
                    voltage_max=max(net.volt),
                )
            )
            for i in range(0, len(p) - 99, 100):
                b = p[i : i + 100]
                if (
                    b.seq[-1] - b.seq[0] != 99
                    or np.any(b.forward)
                    or np.any(b.turn)
                    or np.any(b.pl)
                    or np.any(b.pr)
                ):
                    continue
                amp = abs(np.fft.rfft(b.rate - b.rate.mean())) / 50
                spectra.append(
                    dict(
                        batch=name,
                        slot=slot,
                        seq=b.seq[0],
                        band=max(amp[10:14]),
                        v=b.v.std(),
                        iq=b.liq.std(),
                        rate=b.rate.std(),
                    )
                )
            for j in np.flatnonzero(mask & (a.mode == 1) & (np.roll(a.mode, 1) != 1)):
                clips[f"{name}_{slot}_rise_{j}"] = a[j : j + 540]
            for i in np.flatnonzero(
                mask
                & (a.mode == 2)
                & (a.key == ord("-"))
                & (np.roll(a.key, 1) != ord("-"))
            ):
                start = int(a.seq[i])
                b = a[(a.seq >= start) & (a.seq < start + 540)]
                if (
                    len(b) != 540
                    or np.any(b.mode != 2)
                    or not np.allclose(b.forward[:220], -0.15)
                    or np.any(b.forward[220:])
                ):
                    continue
                z = b[220:]
                x = z.x - z.x[0]
                gain = b.v[:220].mean() / -0.15
                stop.append(
                    dict(
                        batch=name,
                        slot=slot,
                        seq=start,
                        v0=-z.v[0],
                        gain=gain,
                        brake=max(abs(x)),
                        extra=np.abs(
                            np.diff(np.r_[0, x.reshape(-1, 10).mean(1), x[-1]])
                        ).sum()
                        - abs(x[-1]),
                        peak=-min(z.v),
                        tail=rms(z.v[-80:]),
                    )
                )
                clips[f"{name}_{slot}_stop_{start}"] = b
    for key, rows in [("straight", stop), ("spectra", spectra), ("timing", stats)]:
        wr(dest / (key + ".csv"), rows)
    np.savez_compressed(dest / "records.npz", **clips)
    for s in stats:
        name = s["batch"]
        slot = s["slot"]
        b = [x for x in stop if x["batch"] == name and x["slot"] == slot]
        w = [x for x in spectra if x["batch"] == name and x["slot"] == slot]
        print(
            name,
            slot,
            s["n"],
            len(w),
            sum(x["band"] > 0.15 for x in w),
            len(b),
            [
                round(float(np.median([x[k] for x in b])), 4)
                for k in ("v0", "gain", "brake", "peak", "tail")
            ]
            if b
            else "",
        )


if __name__ == "__main__":
    record(sys.argv[1:])
