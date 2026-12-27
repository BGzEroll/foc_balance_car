"""从实车起立首拍重建参考、隐状态与下一拍电机读回，不在丢包处插值。"""

import sys

from read import read, test
from world import lib, np, out


def verify(name):
    test(name)
    a = read(name)
    print("received", len(a), "gaps", int(np.diff(a.seq).sum()) - len(a) + 1)
    for owner in [0, 2]:
        for slot in range(4):
            b = a[(a.owner == owner) & (a.infer > 0) & (a.net == slot)]
            if not len(b):
                continue
            for field in ["infer", "total"]:
                print(
                    owner,
                    slot,
                    len(b),
                    field,
                    *np.round(np.percentile(b[field], [50, 95, 99, 100]), 2),
                    sum(b[field] >= 5000),
                )
    for i in np.flatnonzero((a.mode == 1) & (np.roll(a.mode, 1) != 1)):
        j = np.flatnonzero(a.mode[i:] == 0)
        b = a[i : i + j[0]] if len(j) else a[i:]
        if not len(b):
            continue
        slot = int(b.net[0])
        ind = np.flatnonzero(b.mode == 2)
        ok = np.diff(b.seq) == 1
        ok &= b.mode[:-1] == 2
        if len(ind):
            difference = np.stack((b.ul[:-1] + b.lreq[1:], b.ur[:-1] - b.rreq[1:]))[
                :, ok
            ]
            print(
                "rise",
                b.seq[0],
                b.owner[0],
                slot,
                len(b),
                round(float(b.pitch[0]), 4),
                int(b.us[ind[0]] - b.us[0]),
                float(np.ptp(b.x[:600])),
                np.max(abs(difference), initial=0),
                sum(ok),
                max(abs(b.liq).max(), abs(b.riq).max()),
                b.volt.mean(),
            )
        else:
            print("not active", b.seq[0], slot, len(b))
        if not b.owner[0] or slot not in (1, 2):
            continue
        miss = np.flatnonzero(np.diff(b.seq) != 1)
        if len(miss):
            b = b[: miss[0] + 1]
        h, w, mirror, mode = np.load(out / name / "specs.npy")[slot]
        p = np.load(out / name / f"slot{slot}.npy")
        x = np.zeros((len(b), 16), "f")
        dx = np.where(b.forward != 0, b.x, np.nan)
        dx[0] = b.x[0]
        anchor = dx[
            np.maximum.accumulate(np.where(np.isfinite(dx), np.arange(len(dx)), 0))
        ]
        if mode >= 4:
            anchor = np.empty_like(b.x)
            prev = False
            xo = b.x[0]
            for idx, r in enumerate(b):
                if prev != (r.forward != 0):
                    xo = r.x
                xo += np.float32(0.005) * r.forward
                anchor[idx] = xo
                prev = r.forward != 0
        yaw = np.cumsum(np.r_[b.yaw[0], np.float32(0.005) * b.turn], dtype="f")[1:]
        x[:] = np.column_stack(
            (
                10 * np.sin(b.pitch),
                0.8 * b.rate,
                3 * b.v,
                np.arcsinh(13 * b.forward) if mode == 3 else 3 * b.forward,
                6 * (anchor - b.x),
                0.65 * b.yr,
                0.65 * b.turn,
                2 * np.sin(yaw - b.yaw),
                0.04 * (b.wr - b.wl),
                0.125 * (b.riq - b.liq),
                0.125 * (b.riq + b.liq),
                0.125 * (b.rreq - b.lreq),
                0.125 * (b.rreq + b.lreq),
                0.5 * (b.rdist - b.ldist),
                0.5 * (b.rdist + b.ldist),
                0.4 * (b.volt - 7.6),
            )
        )
        if mode >= 4:
            x[:, 3] = np.arcsinh(7 * b.forward)
            x[:, 4] = np.where(b.forward != 0, 23, 6) * (anchor - b.x)
        if mode == 5:
            x[:, 4] = np.where(
                b.forward != 0, 23 * (anchor - b.x), np.arcsinh(54 * (anchor - b.x))
            )
        if mode == 6:
            x[:, 4] = np.where(
                b.forward != 0, 23 * (anchor - b.x), np.tanh(40 * (anchor - b.x))
            )
        x[0, 11:13] = 0
        np.clip(x, -5, 5, out=x)
        hidden = np.zeros(128, "f")
        z = np.zeros(2, "f")
        aout = np.empty((len(b), 4), "f")
        for k, v in enumerate(x):
            lib.infer(
                p.ctypes.data,
                h,
                w,
                mirror,
                v.ctypes.data,
                hidden.ctypes.data,
                z.ctypes.data,
            )
            aout[k] = (
                4 * np.tanh(z[0] - z[1]),
                4 * np.tanh(z[0] + z[1]),
                hidden[0],
                hidden[1],
            )
        err = abs(aout - np.stack([b.act_l, b.act_r, b.h0, b.h1], axis=1))
        print("replay", len(x), err.max(0), "p99", np.percentile(err, 99, axis=0))


if __name__ == "__main__":
    verify(sys.argv[1])
