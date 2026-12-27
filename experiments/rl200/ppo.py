"""独立 on-policy PPO 对照，在相同三维对象中采集带噪声的新轨迹。"""

import torch as t
from torch import nn

from cem import init, scenario, score
from sim import lib, np, num, out, ptr, r15

lib.sample_policy.argtypes = [ptr, num] + [ptr] * 6


def model(dim):
    return nn.Sequential(
        nn.Linear(19, 24), nn.SiLU(), nn.Linear(24, 24), nn.SiLU(), nn.Linear(24, dim)
    )


def train(name, parent, seed, iters):
    t.set_num_threads(1)
    t.manual_seed(seed)
    rng = np.random.default_rng(seed)
    dest = out / name
    dest.mkdir(exist_ok=True)
    a = model(2)
    v = model(1)
    theta = r15() if parent == "r15" else init(19, 24, rng)[0]
    nn.utils.vector_to_parameters(t.tensor(theta), a.parameters())
    sign = t.ones(19)
    sign[[0, 3, 5, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 18]] = -1

    def actor(x):
        return 0.5 * (a(x) - a(x * sign))

    opt = t.optim.Adam(
        [
            {"params": a.parameters(), "lr": 0.00018 if parent else 0.001},
            {"params": v.parameters(), "lr": 0.003},
        ]
    )
    val_rng = np.random.default_rng(76518)
    val = [scenario(val_rng, i, 3, 540) for i in range(7)]
    gamma = np.exp(-0.005 / 1.2)
    lam = np.exp(-0.005 / 0.11)
    best = -1e9
    steps = 0
    for g in range(iters + 1):
        p = nn.utils.parameters_to_vector(a.parameters()).detach().numpy()
        if g % 4 == 0:
            z, _ = score(p, 19, 24, 1, val)
            if z > best:
                best = z
                np.save(dest / "best.npy", p)
            print(name, g, steps, z, best, flush=True)
            t.save(
                (
                    a.state_dict(),
                    v.state_dict(),
                    opt.state_dict(),
                    steps,
                    rng.bit_generator.state,
                    t.get_rng_state(),
                ),
                dest / "latest.pt",
            )
        if g == iters:
            break
        trajectories = []
        std = 0.04 if parent else 0.16
        for j in range(14):
            length = 400
            c, u = scenario(rng, j % 7, 3 if parent else min(3, g // 28), length)
            c = np.pad(c, (0, 26 - len(c))).astype("f")
            obs = np.empty((length, 19), "f")
            raw = np.empty((length, 2), "f")
            r = np.empty(length, "f")
            noise = rng.normal(0, std, raw.shape).astype("f")
            n = lib.sample_policy(
                c.ctypes.data,
                length,
                u.ctypes.data,
                p.ctypes.data,
                noise.ctypes.data,
                obs.ctypes.data,
                raw.ctypes.data,
                r.ctypes.data,
            )
            trajectories.append((obs[:n], raw[:n], r[:n]))
            steps += n
        x, y, _rewards = (t.from_numpy(np.concatenate(a)) for a in zip(*trajectories))
        with t.no_grad():
            old = actor(x)
            value = v(x).flatten()
            adv = np.zeros(len(x), np.float32)
            k = 0
            for _, _, r in trajectories:
                gae = 0.0
                nv = 0.0
                for j in reversed(range(len(r))):
                    baseline = float(value[j + k])
                    gae = r[j] + gamma * nv - baseline + gamma * lam * gae
                    adv[j + k] = gae
                    nv = baseline
                k += len(r)
            adv = t.from_numpy(adv)
            ret = adv + value
            adv = (adv - adv.mean()) / (adv.std() + 1e-7)
        for _ in range(4):
            for i in t.randperm(len(x)).split(512):
                ratio = (
                    ((old[i] - y[i]) ** 2 - (actor(x[i]) - y[i]) ** 2).sum(1)
                    / (2 * std**2)
                ).exp()
                loss = (
                    -t.minimum(adv[i] * ratio, adv[i] * ratio.clamp(0.8, 1.2)).mean()
                    + 0.5 * (v(x[i]).flatten() - ret[i]).square().mean()
                )
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(
                    list(a.parameters()) + list(v.parameters()), 0.5
                )
                opt.step()


if __name__ == "__main__":
    train("ppo_warm", "r15", 101, 56)
    train("ppo_cold", "", 173, 96)
