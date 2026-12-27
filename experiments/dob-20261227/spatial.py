"""原码按机械角度分箱，仅离线诊断。"""

import numpy as np

from metrics import read, rms, root, save, series, step


def profile(angular, y, nbin=360):
    # 往返经过同一格时保留全部观测，空格周期线性插值。每个相位等权。
    i = np.floor((angular % (2 * np.pi)) * nbin / (2 * np.pi)).astype(int) % nbin
    count = np.bincount(i, minlength=nbin)
    s = np.bincount(i, weights=y, minlength=nbin)
    k = np.flatnonzero(count)
    return np.interp(np.arange(nbin), k, s[k] / count[k], period=nbin), len(k)


def spectrum():
    rows = []
    profiles = {}
    for f in sorted(root.glob("data/*/*.npz")):
        if not (f.stem.startswith("space") or f.stem.startswith("round") or f.stem.startswith("v")):
            continue
        for m, t, te, a, x in read(f):
            if m["wave"] != 4 or np.ptp(a) < 2 * np.pi:
                continue
            v = m["amp"]
            at = (te > 0.3) & (te < te[-1] - 0.05)
            theta = a[at]
            speed = series(te, a, max(0.006, min(0.05, 0.035 / abs(v))))[at]
            err = theta - v * te[at]
            for signal, y in [
                ("iq", x["iq"][at] * 0.001),
                ("dist", x["dist"][at] * 0.001),
                ("speed", speed),
                ("position", err),
                ("comp", x["comp"][at] * 0.001),
            ]:
                if not np.isfinite(y[0]):
                    continue
                p, n = profile(theta, y)
                key = (m["wheel"], m["k"], v, signal)
                profiles.setdefault(key, []).append(p)
                c = 2 * abs(np.fft.rfft(p)) / len(p)
                top = np.argsort(c[1:161])[::-1][:4] + 1
                rows.append(
                    dict(
                        run=f.stem,
                        wheel=m["wheel"],
                        gain=m["k"],
                        v=v,
                        signal=signal,
                        turns=np.ptp(theta) / (2 * np.pi),
                        bins=n,
                        dc=p.mean(),
                        ac=p.std(),
                        peak=max(abs(p - p.mean())),
                        top=" ".join(map(str, top)),
                        **{f"order{j}": c[j] for j in [12, 14, 24, 28, 36, 42, 84]},
                    )
                )
    save(root / "orders.csv", rows)
    consistency = []
    for (wheel, k, v, signal), curves in profiles.items():
        if v < 0 or (wheel, k, -v, signal) not in profiles:
            continue
        a, b = np.mean(curves, axis=0), np.mean(profiles[(wheel, k, -v, signal)], axis=0)
        common, opposite = (a + b) / 2, (a - b) / 2
        if min(np.std(a), np.std(b)) < 1.0e-10:
            continue
        c = 2 * abs(np.fft.rfft(common)) / len(common)
        consistency.append(
            dict(
                wheel=wheel,
                k=k,
                v=v,
                signal=signal,
                repeat=np.corrcoef(curves[0], curves[-1])[0, 1]
                if len(curves) > 1 and min(curves[0].std(), curves[-1].std()) > 1.0e-10
                else np.nan,
                reverse=np.corrcoef(a, b)[0, 1],
                common_rms=common.std(),
                peak=max(abs(common - common.mean())),
                odd_mean=opposite.mean(),
                odd_rms=opposite.std(),
                top=" ".join(map(str, np.argsort(c[1:161])[::-1][:4] + 1)),
                **{f"o{j}": c[j] for j in [12, 14, 24, 28, 36, 42, 84]},
            )
        )
    save(root / "repeatability.csv", consistency)
    return profiles


def noise():
    rows = []
    for f in sorted(root.glob("data/*/still?.npz")):
        for m, t, te, a, x in read(f):
            for name, y in [
                ("iq", x["iq"] * 0.001),
                ("id", x["id"] * 0.001),
                ("raw", a / step),
                ("speed", x["speed"].astype(float)),
                ("dist", x["dist"] * 0.001),
                ("comp", x["comp"] * 0.001),
            ]:
                d = np.median(np.diff(t))
                h = np.arange(0.25, t[-1], d)
                z = np.interp(h, t, y)
                raw = y[t >= 0.25]
                amp = 4 * abs(np.fft.rfft((z - z.mean()) * np.hanning(len(z)))) / len(z)
                freq = np.fft.rfftfreq(len(z), d)
                j = 1 + np.argmax(amp[1:])
                rows.append(
                    {
                        "batch": f.parent.name,
                        "label": f.stem,
                        "k": m["k"],
                        "wheel": m["wheel"],
                        "signal": name,
                        "avg": raw.mean(),
                        "rms": rms(raw),
                        "sd": raw.std(),
                        "pp": np.ptp(raw),
                        "peak": max(abs(raw)),
                        "Hz": freq[j],
                        "amplitude": amp[j],
                    }
                )
    save(root / "noise.csv", rows)


if __name__ == "__main__":
    spectrum()
    noise()
