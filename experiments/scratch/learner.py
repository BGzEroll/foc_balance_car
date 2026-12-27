"""Actor 的参数布局和 actor.cpp 一致。序列按物理回合切块，GRU 只跨块传值。"""

import numpy as np
import torch as th
from torch import nn


class Actor(nn.Module):
    def __init__(self, h, w, mirror):
        super().__init__()
        self.h = h
        self.mirror = mirror
        self.short = nn.Linear(16, 2, False)
        self.enc = nn.Linear(16, w, False)
        self.core = nn.GRU(16, h, batch_first=True) if h else nn.Linear(w, w, False)
        self.head = nn.Linear(w + (h or w), 2, False)
        self.register_buffer("flip", th.tensor([-1.0] * 15 + [1.0]))

    def forward(self, x, state):
        if self.mirror:
            x = th.cat((x, x * self.flip))
        a = self.enc(x).tanh()
        if self.h:
            z = state.view(-1, 2, self.h)
            z = (
                th.cat((z[:, 0], z[:, 1])).contiguous()
                if self.mirror
                else z[:, 0].contiguous()
            )
            b = self.core(x, z[None])[0]
        else:
            b = self.core(a).tanh()
        r = self.head(th.cat((a, b), -1)) + self.short(x)
        if not self.mirror:
            return r
        a, b = r.chunk(2)
        return (a - b) * 0.5

    def load(self, p):
        nn.utils.vector_to_parameters(
            th.as_tensor(p, dtype=th.float32, device=self.flip.device).clone(),
            self.parameters(),
        )
        if self.h:
            self.core.flatten_parameters()

    def array(self):
        return (
            nn.utils.parameters_to_vector(self.parameters())
            .detach()
            .cpu()
            .numpy()
            .copy()
        )


def reward(y, revision=0):
    f, w = y[..., 1], y[..., 2]
    v, r = y[..., 18], y[..., 20]
    quiet = (f == 0) & (w == 0)
    dv = (v - f).abs()
    dr = (r - w).abs()
    cost = 2.6 * th.log1p(dv / 0.095) + 1.75 * th.log1p(dr / 0.5)
    cost += 0.85 * th.log1p(dv / (0.014 + 0.32 * f.abs())) + 0.42 * th.log1p(
        dr / (0.08 + 0.25 * w.abs())
    )
    cost += quiet * (
        0.72 * th.log1p(dv / 0.012) + 0.38 * th.log1p(y[..., 4].abs() / 0.11)
    )
    cost += 0.9 * (v - y[..., 8]).abs() + 0.027 * y[..., 13:15].square().sum(-1)
    if revision:
        cost += quiet * (0.65 * th.log1p(dv / 0.007) + 0.32 * th.log1p(dr / 0.045))
        cost += 1.1 * th.log1p(dv / (0.009 + 0.34 * f.abs())) + 0.6 * th.log1p(
            dr / 0.23
        )
    if revision >= 2:
        # 同拍跟踪和松杆后的残速，制动距离由逐拍绝对速度积分贡献。
        cost += 12 * dv + 2.2 * dr + 9 * dv.square()
        cost += (f == 0) * (22 * v.abs() + 3.5 * th.log1p(v.abs() / 0.026))
        cost += (w == 0) * 1.9 * r.abs()
        cost += 0.45 * th.log1p(y[..., 4].abs() / 0.16) * quiet
    if revision >= 3:
        # 起立柔和度只进入训练回报；正常转弯、加减速不限制车身倾角。
        lift = (y[:, :1, 3].abs() > 0.9) & (y[..., 0] < 1.25)
        cost += lift * (
            0.32 * y[..., 4].square() + 18 * v.abs() + 28 * (v - y[..., 8]).abs()
        )
        cost += 4.5 * (v - f).abs() / (0.1 + f.abs())
    return (10 - cost) * 0.005


def gae(r, v, terminal, gamma=np.exp(-0.005 / 1.1), lam=np.exp(-0.005 / 0.135)):
    # v 多一帧。物理失败截断价值与优势，时间上限只截断优势。
    delta = r + gamma * (~terminal) * v[:, 1:] - v[:, :-1]
    a = th.zeros_like(r)
    carry = 0
    for i in range(r.size(1) - 1, -1, -1):
        carry = delta[:, i] + (gamma * lam) * (~terminal[:, i]) * carry
        a[:, i] = carry
    return a


def create(h, w, mirror, p, device, lr):
    net = Actor(h, w, mirror).to(device)
    net.load(p)
    val = nn.Sequential(
        nn.Linear(16, 64), nn.Tanh(), nn.Linear(64, 64), nn.Tanh(), nn.Linear(64, 1)
    ).to(device)
    opt = th.optim.Adam(
        [
            {"params": net.parameters(), "lr": lr},
            {"params": val.parameters(), "lr": 0.002},
        ],
        eps=1e-5,
    )
    return net, val, opt


def update(bundle, x, old, noise, h, r, term, mask, std, seq, mb, epochs):
    net, value, opt = bundle
    n, t = r.shape
    with th.no_grad():
        v = value(x).squeeze(-1)
        adv = gae(r, v, term)
        target = adv + v[:, :-1]
        adv = (adv - adv[mask].mean()) / (adv[mask].std() + 1e-6)

        def cut(z):
            return z.reshape(n * t // seq, seq, *z.shape[2:])

        data = [cut(z) for z in (x[:, :-1], old, noise, adv, target, mask)]
        states = h[:, ::seq].reshape(n * t // seq, h.shape[-1])
        valid = th.nonzero(data[-1].any(1)).flatten()
    for _ in range(epochs):
        for idx in valid[th.randperm(len(valid), device=x.device)].split(mb):
            a, b, eps, g, ret, m = [z[idx] for z in data]
            cur = net(a, states[idx])
            log = ((eps.square() - (cur - b - eps).square()) / (2 * std**2)).sum(-1)
            ratio = log.clamp(-15, 15).exp()
            loss = (
                -th.minimum(ratio * g, ratio.clamp(0.8, 1.2) * g)
                + 0.5 * (value(a).squeeze(-1) - ret).square()
            )
            obj = (loss * m).sum() / m.sum()
            opt.zero_grad(set_to_none=True)
            obj.backward()
            nn.utils.clip_grad_norm_(net.parameters(), 0.5)
            nn.utils.clip_grad_norm_(value.parameters(), 1.0)
            opt.step()
    return float(obj.detach())
