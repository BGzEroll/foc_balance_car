"""原生 5 ms 策略。CEM 与 PPO 共用对象、因果观测及验证场景。"""

import argparse
import json
import time

import numpy as np

from cem import init
from evaluate import actor, cfg
from fields import PATH, PITCH, SPEED, YAW_RATE
from scale import scaled
from sim import out, run


def extend(p, w):
    # Net2Wider。下游列按副本数分流，非均分使复制行的反向梯度不同。
    if w == 24:
        return p.copy()
    idx = np.arange(w) % 24
    split = 1 + 0.25 * np.sin(np.arange(w))
    split /= np.bincount(idx, weights=split)[idx]
    a, b = p[:456].reshape(24, 19), p[456:480]
    c, d = p[480:1056].reshape(24, 24), p[1056:1080]
    e = p[-50:-2].reshape(2, 24)
    return np.r_[
        a[idx].ravel(),
        b[idx],
        (c[idx][:, idx] * split).ravel(),
        d[idx],
        (e[:, idx] * split).ravel(),
        p[-2:],
    ].astype("f")


def cases(seed, level, dr, n=490, stage=0):
    result = []
    for k in range(8):
        r = np.random.default_rng(seed * 11 + k)
        u = np.zeros((n, 2), "f")
        sign = r.choice([-1, 1])
        c = np.zeros(26, "f")
        c[:15] = cfg
        c[0] = r.uniform(-0.045, 0.045)
        c[15] = 0.113
        if k == 1:
            c[0] = sign * r.uniform(0.1, 0.38)
        if level >= 1:
            if k in (2, 3, 4, 5):
                amp = r.choice([0.055, 0.065, 0.12, 0.18, 0.24])
                end = r.integers(n // 2, 3 * n // 4)
                if k != 3:
                    u[30:end, 0] = sign * amp
                if k in (3, 5):
                    u[40:end, 1] = r.choice([-1, 1]) * r.choice([0.28, 0.45, 0.8, 1.2])
                if k == 4:
                    duration = r.choice([30, 50, 85, 130, 180])
                    u[40 : n - 60, 0] = (
                        np.where(np.arange(n - 100) // duration % 2, 1, -1) * sign * amp
                    )
            if level >= 2 and k in (6, 7):
                c[0] = 1.071 if k == 6 else -0.961
                if n >= 600:
                    u[340:460, 0] = sign * 0.095
            if level >= 2 and k == 1:
                c[12] = sign * 1.15
        # 每个世界一套随机流。DR 不改变指令序列。
        if dr:
            c[2:7] = [
                r.uniform(0.52, 0.84),
                r.uniform(0.89, 1.035),
                r.uniform(0.93, 1.05),
                r.uniform(0.18, 0.86),
                r.integers(2, 6),
            ]
            c[7:12] = [
                r.uniform(-0.027, 0.027),
                r.uniform(0.13, 0.64),
                r.uniform(0.038, 0.09),
                r.uniform(-3, 3),
                r.uniform(7.68, 8.22),
            ]
            c[15:17] = [r.uniform(0.101, 0.123), r.uniform(3, 10)]
            c[19:22] = [r.uniform(0.0001, 0.00055), 1, r.uniform(-0.016, 0.016)]
            c[24] = r.integers(100000)
            if k in (6, 7):
                c[1] = r.uniform(-0.035, 0.035)
            if stage:
                c[21] = r.uniform(-0.032, 0.009)
                c[22] = r.uniform(-0.06, 0.06)
                c[8] = r.uniform(0.23, 0.84)
                c[9] = r.uniform(0.038, 0.087)
                c[4] = r.uniform(0.93, 1.085)
                c[2] = r.uniform(0.47, 0.81)
        if stage and k in (2, 5):
            u[:] = 0
            u[20:215, 0] = 0.065 * sign
            u[275:470, 0] = -0.065 * sign
            if k == 5:
                u[490:590, 1] = 0.28 * sign
        if stage == 3 and k in (1, 4):
            # 仅用于反拨专项。短、中周期均保留，Actor 只收到本拍指令。
            duration = r.choice([30, 42, 50, 62])
            u[:] = 0
            u[60:-50, 0] = (
                sign
                * r.choice([0.06, 0.15])
                * np.where(np.arange(n - 110) // duration % 2, -1, 1)
            )
        if stage == 4 and k in (1, 4, 5):
            # 只在这些场景模拟域突变后的工作点，其它场景保留起立、停车。
            u[:] = 0
            c[3] *= r.uniform(0.71, 0.90)
            c[4] *= r.uniform(0.78, 1.02)
            c[5] = r.uniform(2, 8)
            c[6] = r.integers(4, 9)
            c[11] = r.uniform(6.3, 7.4)
            c[25] = 1.8
            for i in range(60, n - 60, 110):
                u[i : i + 110] = [r.choice([0.35, -0.35, 0]), r.choice([1.4, -1.4, 0])]
        result.append((c, u))
    return result


def reward(t, stage):
    v, h, p, x = t[:, SPEED], t[:, YAW_RATE], t[:, PITCH], t[:, PATH]
    f, w = t[:, 1], t[:, 2]
    du = np.diff(t[:, 11:13], axis=0, prepend=np.zeros((1, 2)))
    sat = lambda z: np.tanh(z * z)
    err = x - 0.005 * np.cumsum(f)
    yaw = 0.005 * np.cumsum(h - w)
    cost = (
        2.4 * sat((v - f) / 0.13)
        + 1.8 * sat((h - w) / 0.55)
        + 1.8 * sat(p / 0.16)
        + 0.7 * sat(yaw / 0.19)
        + 0.95 * sat(err / 0.085)
    )
    cost += (
        0.075 * np.sum(t[:, 13:15] ** 2, axis=1)
        + 0.20 * np.sum(du**2, axis=1)
        + 0.28 * sat((v - t[:, 8]) / 0.13)
    )
    if stage:
        cost += (
            1.3 * sat(err / 0.046) + 0.8 * sat(yaw / 0.11) + 0.75 * sat((v - f) / 0.065)
        )
        if stage == 2:
            cost += 2 * sat((v - f) / 0.12)
    return 8 - cost


def quality(t, n, stage):
    if len(t) < n or t[-1, 23] or t[-1, 28:30].any():
        return -9 + 4 * len(t) / n
    z = reward(t, stage).mean()
    for j, col in enumerate((SPEED, YAW_RATE)):
        u = t[:, 1 + j]
        r = t[:, col]
        if u @ u > 0.01:
            g = u @ r / (u @ u)
            z -= (1.65 if j == 0 else 1.15) * min(abs(g - 0.97), 1.7)
            if stage and j == 0:
                for sign in (-1, 1):
                    mask = u * sign > 0
                    if mask.any():
                        z -= 1.3 * min(abs(r[mask].mean() / u[mask].mean() - 1), 1.5)
    if stage == 3 and np.sum(np.diff(np.sign(t[:, 1])) != 0) > 5:
        u = t[:, 1]
        z -= 4 * min(1.5, abs(1 - u @ t[:, SPEED] / (u @ u)))
    slip = np.ptp(t[-80:, PATH])
    z -= 0.60 * np.tanh(slip / 0.017)
    if abs(t[0, 3]) > 0.9:
        z -= 2 * min(np.ptp(t[:, PATH]), 0.65) + 2 * abs(t[-1, PITCH])
    elif not t[:, 1].any():
        z -= 1.4 * np.tanh(abs(t[-1, PATH]) / 0.04)
    return z


def score(p, scenes, a):
    scores = []
    length = 0
    for c, u in scenes:
        t = run(c, u, p, a.dim, a.width, a.flags)
        scores.append(quality(t, len(u), a.stage))
        length += len(t)
    return np.mean(scores) + 0.12 * min(scores), length


def initial(a):
    if a.cold:
        return init(a.dim, a.width, np.random.default_rng(a.seed))[0]
    return extend(actor(a.parent)[0], a.width)


def save(p, name):
    np.save(name.with_suffix(".tmp.npy"), p)
    name.with_suffix(".tmp.npy").replace(name)


def optimize(a):
    start = time.monotonic()
    dest = out / a.name
    dest.mkdir(exist_ok=True)
    (dest / "params.json").write_text(json.dumps(dict(**vars(a), d=a.dim, w=a.width)))
    val = cases(87462, 2, True, 610, a.stage) + cases(87210, 2, False, 510, a.stage)
    origin = initial(a)
    save(origin, dest / "initial.npy")
    rng = np.random.default_rng(a.seed)
    steps = first = slots = 0
    elapsed = 0
    best = -np.inf
    center = np.zeros(15, "f") if a.scale else origin.copy()
    sigma = np.full_like(center, 0.065 if a.scale else a.sigma)
    if a.cold:
        sigma = init(a.dim, a.width, np.random.default_rng(a.seed))[1]
    if not a.scale and a.flags & 1:
        sigma[-2:] = 0
    if a.ppo:
        import torch
        from torch import nn

        torch.set_num_threads(1)
        torch.manual_seed(a.seed)
        w = a.width

        def mlp(n):
            return nn.Sequential(
                nn.Linear(19, w), nn.SiLU(), nn.Linear(w, w), nn.SiLU(), nn.Linear(w, n)
            )

        net = mlp(2)
        value = mlp(1)
        nn.utils.vector_to_parameters(torch.tensor(origin), net.parameters())
        flip = torch.full((19,), -1.0)
        flip[[1, 2, 4, 10, 17]] = 1.0

        def logits(x):
            return 0.5 * (net(x) - net(x * flip))

        opt = torch.optim.Adam(
            [
                {"params": net.parameters(), "lr": a.lr if not a.cold else 0.001},
                {"params": value.parameters(), "lr": 0.0025},
            ]
        )
    import pickle

    ck = dest / "latest.pkl"
    if a.resume:
        state = pickle.loads(ck.read_bytes())
        first, center, sigma, steps, slots, best, elapsed, rng.bit_generator.state = (
            state[:8]
        )
        if a.ppo:
            net.load_state_dict(state[8])
            value.load_state_dict(state[9])
            opt.load_state_dict(state[10])
            torch.set_rng_state(state[11])

    def model(x):
        return scaled(origin, x) if a.scale else x

    for g in range(first, a.rounds + 1):
        stage = min(2, g // (22 if a.ppo else 7)) if a.cold else 2
        if g % a.check == 0 or g == a.rounds:
            p = model(center)
            s, _ = score(p, val, a)
            save(p, dest / f"g{g:03}.npy")
            if s > best:
                best = s
                save(p, dest / "best.npy")
            sec = time.monotonic() - start + elapsed
            print(
                a.name,
                g,
                steps,
                slots,
                round(s, 5),
                round(best, 5),
                round(sec, 2),
                stage,
                flush=True,
            )
            state = [g, center, sigma, steps, slots, best, sec, rng.bit_generator.state]
            if a.ppo:
                state.extend(
                    [
                        net.state_dict(),
                        value.state_dict(),
                        opt.state_dict(),
                        torch.get_rng_state(),
                    ]
                )
            (dest / "next.pkl").write_bytes(pickle.dumps(state))
            (dest / "next.pkl").replace(ck)
            if g == a.rounds:
                break
        data = cases(a.seed * 10000 + g, stage, not a.nominal, a.length, a.stage)
        if g == 0:
            np.savez_compressed(
                dest / "domain.npz", c=[c for c, u in data], u=[u for c, u in data]
            )
        if not a.ppo:
            noise = rng.normal(size=(a.pop // 2, len(center))).astype("f")
            batch = center + np.concatenate([noise, -noise]) * sigma
            batch[0] = center
            vals = []
            for sample in batch:
                z, n = score(model(sample), data, a)
                vals.append(z)
                steps += n
                slots += a.length * 8
            elite = batch[np.argsort(vals)[-max(3, a.pop // 4) :]]
            center += 0.60 * (elite.mean(0) - center)
            sigma *= 0.985
            continue
        std = 0.13 if a.cold else 0.03
        trajectories = []
        for c, u in data:
            noise = rng.normal(0, std, (len(u), 2)).astype("f")
            t, x = run(c, u, center, 19, w, 1, True, noise)
            rewards = 0.005 * reward(t, a.stage)
            if len(t) < len(u):
                rewards[-1] -= 2.5
            trajectories.append((x, noise[: len(x)], rewards))
            steps += len(t)
            slots += len(u)
        x, noise = [
            torch.from_numpy(np.concatenate(v)) for v in list(zip(*trajectories))[:2]
        ]
        with torch.no_grad():
            old = logits(x)
            target = old + noise
            baseline = value(x).flatten()
            b = baseline.numpy()
            adv = np.zeros_like(b)
            offset = 0
            gamma = np.exp(-0.005 / 1.2)
            lam = np.exp(-0.005 / 0.11)
            for _, _, r in trajectories:
                gae = nv = 0.0
                for j in range(len(r) - 1, -1, -1):
                    idx = offset + j
                    gae = r[j] + gamma * nv - b[idx] + gamma * lam * gae
                    adv[idx] = gae
                    nv = b[idx]
                offset += len(r)
            adv = torch.tensor(adv)
            ret = adv + baseline
            adv = (adv - adv.mean()) / (adv.std() + 1e-7)
        for epoch in range(4):
            for i in torch.randperm(len(x)).split(768):
                ratio = (
                    (noise[i].square() - (logits(x[i]) - target[i]).square()).sum(1)
                    / (2 * std**2)
                ).exp()
                loss = (
                    -torch.minimum(
                        adv[i] * ratio, adv[i] * ratio.clamp(0.8, 1.2)
                    ).mean()
                    + 0.5 * (value(x[i]).flatten() - ret[i]).square().mean()
                )
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(net.parameters(), 0.5)
                nn.utils.clip_grad_norm_(value.parameters(), 0.5)
                opt.step()
        center = nn.utils.parameters_to_vector(net.parameters()).detach().numpy().copy()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("name")
    for k, v in {
        "seed": 1201,
        "dim": 19,
        "width": 24,
        "flags": 1,
        "rounds": 24,
        "length": 490,
        "pop": 16,
        "check": 4,
        "lr": 0.00012,
        "sigma": 0.0035,
        "stage": 0,
        "parent": "policy555",
    }.items():
        ap.add_argument("--" + k, type=type(v), default=v)
    for k in ["cold", "nominal", "scale", "ppo", "resume"]:
        ap.add_argument("--" + k, action="store_true")
    optimize(ap.parse_args())
