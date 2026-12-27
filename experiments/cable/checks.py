"""检查真实请求采纳、基线和新架构板端归一化，以及控制帧与物理步的切换。"""

import json
import sys

import numpy as np
from objects import nominal
from read import read

from engine import lib, model, out, run
from metrics import write

batches = ["cable0", "cableA", "cableB", "cableC", "cableD", "repeat"]


def check(name):
    a = read(name)
    b = a[a.owner == 2]
    valid = (np.diff(b.seq) == 1) & (b.mode[:-1] == 2)
    diff = max(
        abs(
            np.r_[b.ul[:-1] + b.lreq[1:], b.ur[:-1] - b.rreq[1:]].reshape(2, -1)[
                :, valid
            ]
        ).max(),
        0,
    )
    gaps = np.flatnonzero(np.diff(b.seq) != 1)
    t = dict(
        batch=name,
        n=len(b),
        duration=(b.us[-1] - b.us[0]) * 1e-6,
        gaps=int(b.seq[-1]) - int(b.seq[0]) + 1 - len(b),
        pairs=valid.sum(),
        err=diff,
        vmin=b.volt.min(),
        vmax=b.volt.max(),
        dt=max(b.dt),
        over=sum(b.total >= 5000),
        pitch=b.pitch[0],
        rise_peak=abs(b.rate[:220]).max(),
        rise_dist=np.ptp(b.x[:500]),
        capture=np.argmax(b.mode == 2) * 0.005,
        request=max(abs(b.ul).max(), abs(b.ur).max()),
        ref=max(abs(b.lref).max(), abs(b.rref).max()),
        iq=max(abs(b.liq).max(), abs(b.riq).max()),
    )
    for f in ["infer", "total"]:
        for k in [50, 95, 99, 100]:
            t[f + str(k)] = np.percentile(b[f], k)
    if name == "cable0":
        return t
    # 从第一次起立起，遇到第一个序号空洞即结束状态回放。
    a = b[: gaps[0] + 1] if len(gaps) else b
    cfg = json.loads((out / name / "actor.json").read_text())
    p = np.load(out / name / "slot2.npy")
    dim = cfg["dim"]
    encoding = cfg.get("encoding", 0)
    state = np.zeros(64, "f")
    z = np.zeros(2, "f")
    saved = []
    active = [0, 0]
    anchor = [0.0, 0.0]
    previous = [0, 0]
    memory = np.float32(0)
    stick = np.float32(0)
    motion = np.float32(0)
    for i, r in enumerate(a):
        cp = np.cos(r.pitch)
        sy = np.sin(r.roll)
        cx = np.sqrt(max(0, cp * cp - sy * sy))
        sr = sy / max(0.2, cp)
        cr = cx / max(0.2, cp)
        prev = 0 if i == 0 else 1
        x = [
            -10 * np.sin(r.pitch),
            sy,
            cx,
            0.8 * r.roll_rate,
            0.8 * (cr * r.rate + sr * cp * r.yr),
            0.65 * (cr * cp * r.yr - sr * r.rate),
            0.04 * r.wl,
            0.04 * r.wr,
            3 * r.v,
            np.arcsinh(7 * r.forward),
            0.65 * r.turn,
            np.arcsinh(7 * previous[0]),
            0.65 * previous[1],
            -0.25 * r.liq,
            0.25 * r.riq,
            -0.25 * prev * r.lreq,
            0.25 * prev * r.rreq,
            -2 * r.lcomp,
            2 * r.rcomp,
            0.4 * (r.volt - 7.6),
        ]
        if encoding == 1:
            x[11] = np.arcsinh(55 * previous[0]) / 3
        if encoding == 3:
            x[11] = 4 * previous[0]
        if encoding == 4:
            x[9] = 4 * r.forward
        previous = [r.forward, r.turn]
        for k, where in enumerate([r.x, r.yaw]):
            ok = abs(r.yr) < 0.14 if k else abs(r.v) < 0.055 and abs(r.rate) < 0.28
            if not k and cfg["reference"] == 3 and i >= 16:
                ok |= (
                    abs(r.v) < 0.2
                    and abs(r.v - a.v[i - 16]) < 0.032
                    and abs(r.rate) < 0.32
                )
            if previous[k] != 0:
                active[k] = 0
            elif active[k] < 10:
                active[k] = active[k] + 1 if ok else 0
                if active[k] == 10:
                    anchor[k] = where
            e = anchor[k] - where if active[k] == 10 else 0
            x.append(2 * np.sin(e) if k else 22 * e)
        if encoding == 5:
            g = np.tanh(7 * abs(r.forward))
            x.extend(
                [
                    4 * r.forward,
                    np.tanh(40 * r.forward),
                    g * np.clip(x[8], -5, 5),
                    g * np.clip(x[0], -5, 5),
                ]
            )
        if encoding >= 7:
            memory += (
                0.004 if encoding >= 11 else 0.0025 if encoding == 10 else 0.008
            ) * (np.clip(x[0], -5, 5) - memory)
            x.extend(
                [
                    4 * r.forward,
                    np.tanh(40 * r.forward),
                    (r.forward**2 / 0.36 if encoding == 7 else abs(r.forward) / 0.6)
                    * np.clip(x[8], -5, 5),
                    np.tanh(32 * abs(r.forward)) * memory,
                ]
            )
        if encoding >= 12:
            motion += 0.005 * (np.clip(x[8], -5, 5) - motion)
            x[24] = abs(r.forward) / 0.6 * motion
        if encoding >= 9:
            rod = np.tanh((24 if encoding == 13 else 9) * r.forward)
            x.extend(
                [rod, np.tanh((78 if encoding == 13 else 32) * abs(r.forward)) * stick]
            )
            stick += (
                0.007 if encoding == 13 else 0.009 if encoding == 11 else 0.016
            ) * (rod - stick)
        if encoding == 6:
            memory += r.forward - (a.forward[i - 80] if i >= 80 else 0)
            g = np.tanh(7 * abs(r.forward))
            x.extend(
                [
                    4 * r.forward,
                    np.tanh(40 * r.forward),
                    g * 0.05 * memory,
                    g * np.clip(10 * (r.x - a.x[i - 80]), -5, 5) if i >= 80 else 0,
                ]
            )
        x = np.clip(np.array(x, "f"), -5, 5)
        assert x.size == dim
        lib.infer(
            p.ctypes.data, dim, x.ctypes.data, state.ctypes.data, z.ctypes.data, 1, 1
        )
        saved.append(
            [
                4 * np.tanh(z[0] - z[1]) - r.act_l,
                4 * np.tanh(z.sum()) - r.act_r,
                state[0] - r.h0,
                state[1] - r.h1,
            ]
        )
    t.update(
        replay=len(saved),
        action_diff=np.max(abs(np.array(saved)[:, :2])),
        hidden_diff=np.max(abs(np.array(saved)[:, 2:])),
    )
    return t


def physics():
    p, cfg = model("catch/g008.npy")
    c = nominal()
    c[18] = 1
    a = np.zeros((2020, 17), "f")
    a[500:800, 0] = 0.15
    y, x, h = run(p, c, a, cfg)
    assert len(y) == len(a) and not h[0].any()
    assert y[320, 45] == y[1599, 45] and y[1600, 45] == 5 and y[1600, 46] == 6
    assert np.allclose(x[1:, 15:17], y[:-1, 11:13] * 0.25)
    assert np.allclose(x[:, 17:19], 2 * y[:, 35:37]) and abs(y[:, 35]).max() > 0.1
    assert np.array_equal(y, run(p, c, a, cfg)[0])
    c[18] = 0
    r = run(p, c, a, cfg)[0]
    assert np.all(r[:, 45] == c[5])
    print("8s", y[[320, 1599, 1600, 1601]][:, [0, 32, 45, 46, 47, 48, 49]])
    print("regular", r[-1, [0, 32, 45, 46]])
    a[1200:, 6] = 0.08
    a[1200:, 12] = 0.08
    a[1200:, 13] = 0.025
    t = run(p, c, a, cfg)[0]
    assert np.array_equal(t[:1200], r[:1200]) and np.allclose(
        t[1200, 11:13], r[1200, 11:13]
    )
    print("wrench", t[1200, 40:45], t[1300, 17] - r[1300, 17])


if __name__ == "__main__":
    physics()
    if len(sys.argv) > 1:
        rows = [check(b) for b in batches]
        write("results/board.csv", rows)
        for r in rows:
            print(
                r["batch"],
                r["n"],
                r.get("replay"),
                r.get("action_diff"),
                r.get("hidden_diff"),
                r["err"],
            )
