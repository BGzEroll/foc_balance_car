"""并行 CPU MuJoCo 与 CUDA PPO。回合截断自举，序列起点使用实际 rollout 隐状态。"""

import json
import math
import os
import sys
import time
from multiprocessing import get_context

from engine import Config, np, out, run, status, transfer
from scenes import scene


def sample(job):
    p, cfg, seed, k, n, std, rev = job
    c, a = scene(seed, k, n, rev)
    eps = np.random.default_rng(seed + 310000000).normal(0, std, (n, 2)).astype("f")
    y, x, h = run(p, c, a, cfg, eps)
    # 最后一行只用来估计 V(s_T)。若第 T+1 次动作后的物理步才出现
    # 接触或求解失败，不能倒算成本次轨迹的终止；到达 s_T 时的姿态退出仍有效。
    m = min(n - 1, len(y))
    terminal = status(y, n) != "time" and not (len(y) == n and y[-1, 39] in (1, 2))
    return y[:m], x[: m + 1], h[:m], eps[:m], terminal


def train(
    pool,
    job,
    d,
    parent,
    seed,
    iterations,
    worlds,
    length,
    aux,
    rev,
    lr,
    reference,
    mirror,
):
    import torch as t
    from torch import nn

    t.set_num_threads(1)
    t.backends.cuda.matmul.allow_tf32 = False
    t.backends.cudnn.allow_tf32 = False
    t.manual_seed(seed)
    cfg = Config(d, reference, 0, mirror, 1, int(os.getenv("ENCODING", "0")))
    dest = out / job
    dest.mkdir(exist_ok=True)
    cfg.save(dest)
    settings = dict(
        encoding=cfg.encoding,
        job=job,
        dim=d,
        parent=parent,
        seed=seed,
        iterations=iterations,
        worlds=worlds,
        length=length,
        aux=aux,
        rev=rev,
        lr=lr,
        reference=reference,
        mirror=mirror,
    )
    (dest / "job.json").write_text(json.dumps(settings, indent=2))

    class Actor(nn.Module):
        def __init__(self):
            super().__init__()
            self.skip = nn.Linear(d, 2, False)
            self.enc = nn.Linear(d, 32, False)
            self.cell = nn.GRU(d, 32, batch_first=True)
            self.head = nn.Linear(64, 2, False)
            flip = -t.ones(d)
            flip[2] = flip[19] = 1
            self.register_buffer("flip", flip)

        def forward(self, x, h):
            if mirror:
                x = t.cat((x, x * self.flip))
                h = t.cat(h.chunk(2, 1))
            else:
                h = h[:, :32]
            z = self.cell(x, h[None])[0]
            y = self.skip(x) + self.head(t.cat((self.enc(x).tanh(), z), -1))
            if not mirror:
                return y, z
            a, b = y.chunk(2)
            return 0.5 * (a - b), z.chunk(2)[0]

    actor = Actor().cuda()
    p = np.load(out / parent)
    if len(p) == 5472:
        p = transfer(p, d, seed)
    nn.utils.vector_to_parameters(t.from_numpy(p).cuda(), actor.parameters())
    actor.cell.flatten_parameters()
    critic = nn.Sequential(
        nn.Linear(d, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, 1)
    ).cuda()
    decoder = nn.Linear(32, 2).cuda()
    optim = t.optim.Adam(
        [
            dict(params=actor.parameters(), lr=lr),
            dict(params=critic.parameters(), lr=0.002),
            dict(params=decoder.parameters(), lr=0.002),
        ],
        eps=1e-5,
    )
    mods = [actor, critic, decoder, optim]
    start = time.monotonic()
    steps = begin = 0
    if "--resume" in sys.argv:
        ck = t.load(dest / "latest.pt", weights_only=False, map_location="cpu")
        for m, state in zip(mods, ck["state"]):
            m.load_state_dict(state)
        steps, begin = ck["progress"]
        t.cuda.set_rng_state(ck["rng"])

    def array():
        return nn.utils.parameters_to_vector(actor.parameters()).detach().cpu().numpy()

    np.save(dest / "initial.npy", p)
    for j in range(begin, iterations):
        n = length if j % 5 != 4 else 2 * length
        b = worlds if j % 5 != 4 else worlds // 2
        std = np.array([0.033, 0.023], "f") * (1 - 0.32 * j / iterations)
        a = time.monotonic()
        weights = array()
        roll = pool.map(
            sample,
            [
                (
                    weights,
                    cfg,
                    seed * 1000000 + j * worlds + i,
                    i + j * 11,
                    n + 1,
                    std,
                    rev,
                )
                for i in range(b)
            ],
            chunksize=2,
        )
        y = np.zeros((b, n, 50), "f")
        x = np.zeros((b, n + 1, d), "f")
        h = np.zeros((b, n, 64), "f")
        noise = np.zeros((b, n, 2), "f")
        mask = np.zeros((b, n), bool)
        fail = np.zeros_like(mask)
        for i, (t0, x0, h0, eps, bad) in enumerate(roll):
            m = len(t0)
            y[i, :m] = t0
            x[i, : len(x0)] = x0
            h[i, :m] = h0
            noise[i, :m] = eps
            mask[i, :m] = True
            fail[i, m - 1] = bad
        steps += int(mask.sum())
        sim_s = time.monotonic() - a
        y, x, h, noise, mask, fail = [
            t.from_numpy(v).cuda() for v in (y, x, h, noise, mask, fail)
        ]
        speed, turn, v, w = y[:, :, 1], y[:, :, 2], y[:, :, 18], y[:, :, 20]
        q = speed == 0
        r = turn == 0
        idx = t.arange(n, device="cuda")[None]
        last = t.cummax(t.where(~q, idx, -999), 1).values
        braking = q & ((idx - last) <= 100)
        park = q & ~braking
        last_v = v.gather(1, last.clamp_min(0))
        diff_i = t.diff(y[:, :, 11:13], dim=1, prepend=y[:, :1, 11:13]).abs().mean(2)
        costs = t.stack(
            [
                ~q
                * (
                    8 * (v - speed).abs()
                    + 2 * t.log1p((v - speed).abs() / (0.02 + 0.22 * speed.abs()))
                ),
                2 * t.log1p((w - turn).abs() / (0.12 + 0.16 * turn.abs()))
                + 1.4 * (w - turn).abs(),
                braking
                * (
                    23 * v.abs()
                    + 15 * (-last_v.sign() * v).relu()
                    + 10 * (v.abs() - last_v.abs()).relu()
                ),
                park
                * (
                    4 * t.log1p(v.abs() / 0.008)
                    + 22 * v.abs()
                    + 0.7 * t.log1p(y[:, :, 4].abs() / 0.055)
                ),
                (q & r) * 0.72 * t.log1p(diff_i / 0.075),
                (idx < 220)
                * (y[:, :1, 3].abs() > 0.9)
                * (0.12 * y[:, :, 4].square() + 9 * (v - y[:, :, 8]).abs()),
            ]
        )
        if rev:
            costs[3] *= 1.4
        if rev == 3:
            costs[0] += ~q * (4 * (speed - v).abs() / (0.012 + speed.abs())).clamp(
                max=20
            )
        reward = (10 - costs.sum(0)) * 0.005 - 6 * fail
        # 训练专用标签为上一物理区间的纵向力和偏航力矩，不取未来指令。
        load = t.stack(
            [
                (y[:, :, 40] * y[:, :, 27].cos() + y[:, :, 41] * y[:, :, 27].sin())
                / 0.12,
                y[:, :, 43] / 0.004,
            ],
            -1,
        )
        label = t.zeros_like(load)
        label[:, 1:] = load[:, :-1]
        with t.no_grad():
            value = critic(x).squeeze(-1)
            gamma = math.exp(-0.005 / 2.4)
            lam = math.exp(-0.005 / 0.32)
            delta = reward + gamma * value[:, 1:] * (~fail) - value[:, :-1]
            adv = t.zeros_like(delta)
            carry = 0
            for i in range(n - 1, -1, -1):
                carry = mask[:, i] * (delta[:, i] + gamma * lam * (~fail[:, i]) * carry)
                adv[:, i] = carry
            ret = value[:, :-1] + adv
            adv = (adv - adv[mask].mean()) / (adv[mask].std() + 1e-6)

        def split(z):
            return z.reshape(-1, 128, *z.shape[2:])

        data = list(
            map(split, (x[:, :-1], y[:, :, 33:35], noise, mask, ret, adv, label))
        )
        states = h[:, ::128].reshape(-1, 64)
        valid = t.nonzero(data[3].any(1)).flatten()
        if j == begin:
            with t.no_grad():
                logits, _ = actor(data[0], states)
                error = float((logits - data[1]).abs()[data[3]].max())
                print("parity", error, flush=True)
                assert error < 0.00005
        sd = t.tensor(std, device="cuda")
        for _ in range(4):
            for ids in valid[t.randperm(len(valid), device="cuda")].split(128):
                obs, old, eps, keep, target, g, truth = [z[ids] for z in data]
                pred, latent = actor(obs, states[ids])
                ratio = (
                    ((eps**2 - (pred - old - eps) ** 2) / (2 * sd**2))
                    .sum(-1)
                    .clamp(-15, 15)
                ).exp()
                policy = -t.minimum(g * ratio, g * ratio.clamp(0.8, 1.2))
                vloss = (critic(obs).squeeze(-1) - target).square()
                aloss = (decoder(latent) - truth).square().mean(-1)
                objective = (
                    (policy + 0.5 * vloss + aux * aloss) * keep
                ).sum() / keep.sum()
                optim.zero_grad(set_to_none=True)
                objective.backward()
                nn.utils.clip_grad_norm_(
                    actor.parameters(), 0.5, error_if_nonfinite=True
                )
                nn.utils.clip_grad_norm_(critic.parameters(), 1)
                optim.step()
        t.cuda.synchronize()
        tt = time.monotonic()
        if (j + 1) % 4 == 0 or j + 1 == iterations:
            np.save(dest / f"g{j + 1:03}.npy", array())
        t.save(
            dict(
                state=[m.state_dict() for m in mods],
                rng=t.cuda.get_rng_state(),
                progress=(steps, j + 1),
            ),
            dest / "next.pt",
        )
        (dest / "next.pt").replace(dest / "latest.pt")
        print(
            job,
            j + 1,
            steps,
            round(tt - start, 2),
            round(sim_s, 2),
            int(fail.sum()),
            int(mask.sum()),
            int((mask & (y[:, :, 44] > 0)).sum()),
            int((mask & braking).sum()),
            int((mask & park).sum()),
            int(t.cuda.max_memory_allocated() / 2**20),
            *np.round(costs[:, mask].mean(1).cpu().numpy(), 4),
            round(float(aloss.detach().mean()), 4),
            flush=True,
        )


if __name__ == "__main__":
    name, d, parent, seed, iters, b, n, aux, rev, lr, ref, mirror = sys.argv[1:13]
    with get_context("fork").Pool(12) as pool:
        train(
            pool,
            name,
            int(d),
            parent,
            int(seed),
            int(iters),
            int(b),
            int(n),
            float(aux),
            int(rev),
            float(lr),
            int(ref),
            int(mirror),
        )
