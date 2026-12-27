import argparse
import json
import os
import time

import numpy as np
import torch as t

from commands import counts, sequence
from learner import create, reward, update
from world import alive, domain, out, run


def validate(p, a):
    r = np.random.default_rng(17101)
    scores = []
    survive = 0
    up = 0
    for k in [0, 1, 2, 3, 4, 5, 6, 8, 11, 12, 13, 14, 0, 0, 0, 0]:
        c = domain(r, 1)
        if len(scores) >= 12:
            c[0] = 1.071 if len(scores) % 2 == 0 else -0.961
        else:
            c[0] = r.uniform(-0.08, 0.08)
        u = sequence(r, k, 1, 640)
        y = run(p, c, u, a.h, a.w, a.mirror, a.mode)[0]
        if alive(y, len(u)):
            survive += 1
            up += int(len(scores) >= 12)
            z = reward(t.tensor(y), 1).mean().item() * 200
            for col, idx in [(1, 18), (2, 20)]:
                q = y[:, col]
                if q @ q > 0.0001:
                    z -= min(2, abs(1 - q @ y[:, idx] / (q @ q)))
            if k == 0:
                z -= min(4, abs(y[-1, 18]) * 10 + np.ptp(y[-100:, 17]) * 15)
            scores.append(z)
        else:
            scores.append(-20 + 5 * len(y) / len(u))
    return np.mean(scores), survive, up


def loop(a):
    t.set_num_threads(1)
    t.manual_seed(a.seed)
    r = np.random.default_rng(a.seed)
    src = out / a.source
    p = np.load(src / a.weight)
    path = out / a.name
    path.mkdir(exist_ok=True)
    (path / "config.json").write_text(json.dumps(vars(a)))
    bundle = create(a.h, a.w, a.mirror, p, "cpu", a.lr)
    actor, value, opt = bundle
    best = -1e9
    start = 0
    steps = 0
    sec = 0
    stats = np.zeros((4, 2, 12), "i8")
    if a.resume:
        q = t.load(path / "latest.pt", map_location="cpu", weights_only=False)
        for m, d in zip(bundle, q["state"]):
            m.load_state_dict(d)
        r.bit_generator.state = q["rng"]
        t.set_rng_state(q["torch"])
        start = q["g"]
        steps = q["steps"]
        best = q["best"]
        sec = q["seconds"]
        stats = q["stats"]
    begin = time.monotonic()
    for g in range(start, a.iters + 1):
        level = min(3, g // 30 + a.base)
        p = actor.array()
        if g % 10 == 0 or g == a.iters:
            score, ok, up = validate(p, a)
            elapsed = time.monotonic() - begin + sec
            print(
                a.name,
                g,
                steps,
                round(elapsed, 2),
                level,
                round(score, 5),
                ok,
                up,
                round(best, 5),
                flush=True,
            )
            np.save(path / f"g{g:04}.npy", p)
            if score > best:
                best = score
                np.save(path / "best.npy", p)
            t.save(
                dict(
                    state=[m.state_dict() for m in bundle],
                    rng=r.bit_generator.state,
                    torch=t.get_rng_state(),
                    steps=steps,
                    g=g,
                    best=best,
                    seconds=elapsed,
                    stats=stats,
                ),
                path / "next.pt",
            )
            os.replace(path / "next.pt", path / "latest.pt")
            np.save(path / "stats.npy", stats)
        if g == a.iters:
            break
        # 截断点实际追加一个观测供 bootstrap。每次收集多个完整物理回合。
        n = 12
        length = 512 if level < 2 else (1792 if g % 7 == 3 else 768)
        if level == 3 and g % 23 == 7:
            n = 4
            length = 6400
        x = np.zeros((n, length + 1, 16), "f")
        h = np.zeros((n, length, 2 * a.h), "f")
        y = np.zeros((n, length, 45), "f")
        noise = np.zeros((n, length, 2), "f")
        valid = np.zeros((n, length), bool)
        term = np.zeros_like(valid)
        std = np.array([0.043, 0.023], "f") * (0.82 if level >= 2 else 1.0)
        for j in range(n):
            idx = (j + g * 3) % 16
            c = domain(
                np.random.default_rng(500000 + a.seed * 100000 + g * 20 + j),
                0 if a.nominal else (2 if a.rev else 1),
            )
            c[0] = r.uniform(-0.08, 0.08)
            if j < 2:
                c[0] = 1.071 if (j + g) % 2 else -0.961
            if j == 2:
                c[0] = r.uniform(-0.42, 0.42)
            if length >= 1792 and j == 2:
                c[18] = 1
            commands = sequence(r, idx, level, length)
            commands[:, 2:4] = r.normal(size=(length, 2)) * std
            data = np.vstack([commands, commands[-1]])
            b, o, m = run(p, c, data, a.h, a.w, a.mirror, a.mode)
            size = min(len(b), length)
            steps += size
            x[j, : len(o)] = o
            h[j, :size] = m[:size]
            y[j, :size] = b[:size]
            noise[j, :size] = commands[:size, 2:4]
            valid[j, :size] = True
            if len(b) <= length:
                term[j, size - 1] = True
            stats[level, 0] += counts(commands)
            stats[level, 1] += counts(commands[:size])
        y = t.tensor(y)
        term = t.tensor(term)
        rew = reward(y, a.rev) - term * 3
        update(
            bundle,
            t.tensor(x),
            y[:, :, 33:35],
            t.tensor(noise),
            t.tensor(h),
            rew,
            term,
            t.tensor(valid),
            t.tensor(std),
            64,
            32,
            3,
        )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("source")
    for k, v in dict(
        weight="warm.npy",
        seed=5101,
        h=32,
        w=32,
        mirror=1,
        mode=0,
        lr=0.00014,
        base=0,
        rev=0,
        iters=130,
    ).items():
        ap.add_argument("--" + k, type=type(v), default=v)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--nominal", action="store_true")
    loop(ap.parse_args())
