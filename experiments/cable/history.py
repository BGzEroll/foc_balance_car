"""旧串口完整窗口反事实。每段预热 220 帧，逐维替换，检查与首拍实报的差。"""

from pathlib import Path

import numpy as np
from world import lib

from metrics import braking, write

root = Path(__file__).resolve().parent.parent / "scratch"
p = np.load(root / "holdbrake.npy")


def step(v, h):
    z = np.zeros(2, "f")
    lib.infer(p.ctypes.data, 32, 32, 1, v.ctypes.data, h.ctypes.data, z.ctypes.data)
    l, r = 4 * np.tanh(z[0] - z[1]), 4 * np.tanh(z.sum())
    return np.array([(l + r) / 2, (r - l) / 2])


def analyse():
    import json

    headings = json.loads(Path("results/heading.json").read_text())
    rows = []
    examples = []
    effects = []
    for key, data in np.load(root / "results/brake/records.npz").items():
        if not key.startswith(("brake3_2_stop_", "brake6_1_stop_")):
            continue
        a = data.view(np.recarray)
        assert (
            len(a) == 540
            and np.all(np.diff(a.seq) == 1)
            and all(a.mode == 2)
            and np.allclose(a.forward[:220], -0.15)
            and not a.forward[220:].any()
        )
        raw = (a.ul + a.ur) * 0.5
        meas = (a.riq - a.liq) * 0.5
        rows.append(
            dict(
                key=key,
                prev=raw[219],
                dt=np.mean(np.diff(a.us)),
                left_age=np.median(a.us.astype(float) - a.lus),
                right_age=np.median(a.us.astype(float) - a.rus),
                **braking(
                    a.x[220:],
                    a.v[220:],
                    a.yr[220:],
                    a.rate[220:],
                    raw[220:],
                    meas[220:],
                    -1,
                ),
            )
        )
        # 纵向命令段起点可重建，航向锚点和片段开头的隐藏态从更长实测前史获取。

        heading = np.float32(headings[key])
        h = np.zeros(128, "f")
        anchor = a.x[0]
        last = np.zeros(16, "f")
        for idx, r in enumerate(a[:224]):
            if idx == 220:
                anchor = r.x
            anchor += np.float32(0.005) * r.forward
            heading += np.float32(0.005) * r.turn
            v = np.array(
                [
                    10 * np.sin(r.pitch),
                    0.8 * r.rate,
                    3 * r.v,
                    np.arcsinh(7 * r.forward),
                    (23 if r.forward else 6) * (anchor - r.x),
                    0.65 * r.yr,
                    0.65 * r.turn,
                    2 * np.sin(heading - r.yaw),
                    0.04 * (r.wr - r.wl),
                    0.125 * (r.riq - r.liq),
                    0.125 * (r.riq + r.liq),
                    0.125 * (r.rreq - r.lreq),
                    0.125 * (r.rreq + r.lreq),
                    0.5 * (r.rdist - r.ldist),
                    0.5 * (r.rdist + r.ldist),
                    0.4 * (r.volt - 7.6),
                ],
                "f",
            ).clip(-5, 5)
            if idx == 220:
                for label, ids in [
                    ("unchanged", []),
                    ("command", [3]),
                    ("position", [4]),
                    ("both", [3, 4]),
                    ("last", [11, 12]),
                    ("iq", [9, 10]),
                    ("dob", [13, 14]),
                    ("hidden", []),
                ]:
                    q = v.copy()
                    q[ids] = last[ids]
                    state = h.copy()
                    if label == "hidden":
                        state.fill(0)
                    if label == "position" or label == "both":
                        q[4] = 23 * (
                            a.x[0] + np.float32(0.005) * np.sum(a.forward[:220]) - r.x
                        )
                    common, diff = step(q, state)
                    effects.append(
                        dict(
                            key=key,
                            label=label,
                            common=common,
                            diff=diff,
                            error=common - raw[idx],
                        )
                    )
            est = step(v, h)
            last = v
            if idx >= 217:
                examples.append(
                    dict(
                        key=key,
                        k=idx - 220,
                        **{f"x{k}": z for k, z in enumerate(v)},
                        **{
                            n: r[n]
                            for n in "pitch rate x v yaw yr wl wr forward turn liq riq lcomp rcomp ldist rdist lreq rreq volt ul ur h0 h1".split()
                        },
                        common=est[0],
                        diff=est[1],
                    )
                )
    for n, b in [("old", rows), ("frames", examples), ("local", effects)]:
        write("results/" + n + ".csv", b)
    for k in rows[0]:
        if k != "key":
            print(k, np.median([z[k] for z in rows]))
    for k in dict.fromkeys(e["label"] for e in effects):
        z = [e for e in effects if e["label"] == k]
        print(
            k,
            *np.median([[e["common"], e["diff"]] for e in z], axis=0),
            max(abs(e["error"]) for e in z),
        )


if __name__ == "__main__":
    analyse()
