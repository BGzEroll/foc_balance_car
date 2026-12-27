"""对每个连续实车段重放观测/动作。遇到丢包即终止该段核对，不插值。"""

import numpy as np

from export import python_act


def reconstruct(a):
    s = a[0]
    target = np.float32(s.x)
    heading = np.float32(s.yaw)

    brake = False
    xs = []
    for r in a:
        if r.forward != 0:
            target += np.float32(0.005) * r.forward
            brake = True
            start = r.v
        elif brake:
            target = r.x
            if abs(r.v) < 0.03 or start * r.v <= 0:
                brake = False
        heading += np.float32(0.005) * r.turn
        xs.append(
            [
                5 * np.sin(r.pitch),
                -5 * np.sin(r.roll) * np.cos(r.pitch),
                np.cos(r.roll) * np.cos(r.pitch),
                r.rate / 2,
                r.roll_rate / 2,
                r.yr / 2,
                r.v / 0.30,
                (r.wr - r.wl) * 0.08,
                (target - r.x) * 4,
                np.sin(heading - r.yaw),
                np.cos(heading - r.yaw),
                r.forward / 0.4,
                r.turn / 1.6,
                -r.liq / 4,
                r.riq / 4,
                0,
                0,
                (r.volt - 7.5) / 1.5,
                (r.v - r.forward) / 0.4,
            ]
        )
    x = np.array(xs, dtype="f")
    x[1:, 15] = -a.lreq[1:] / 4
    x[1:, 16] = a.rreq[1:] / 4
    return np.clip(x, -5, 5)


if __name__ == "__main__":
    p = np.load("policy555.npy")
    data = np.load("board.npz")
    for k in data.files:
        if not k.startswith("actor555"):
            continue
        t = data[k].view(np.recarray)
        gap = np.where(np.diff(t.seq) != 1)[0]
        if len(gap):
            t = t[: gap[0] + 1]
        err = abs(python_act(p, reconstruct(t)) - np.column_stack((t.act_l, t.act_r)))
        print(k, len(t), err.max(), np.mean(err))
        assert err.max() < 0.0001
        assert np.all(-t.lreq[1:] == t.act_l[:-1]) and np.all(t.rreq[1:] == t.act_r[:-1])
