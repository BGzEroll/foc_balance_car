"""WSL 上单 CUDA Graph 每次执行一拍策略和 5 次接触步，限制回放占空比。"""

import json
import math
import os
import sys
import time
from pathlib import Path

import mujoco as mj
import mujoco_warp as mw
import numpy as np
import torch as t
import warp as wp

t.set_num_threads(1)
t.cuda.set_per_process_memory_fraction(0.16)
t.backends.cuda.matmul.allow_tf32 = False
wp.init()
wp.set_device("cuda:0")
stream = t.cuda.Stream()
duty = float(os.getenv("DUTY", ".16"))
correction = int(sys.argv[1]) >= 500
dev = "cuda"
pop = 48
trials = 8
n = pop * trials
m = mj.MjModel.from_xml_path("fitted.xml")
m.opt.iterations = 6 if int(sys.argv[1]) == 331 else 18
model = mw.put_model(m, batch_sizes={"geom_friction": n})
data = mw.make_data(m, nworld=n, nconmax=24, njmax=96)
q, v, ctrl, warm = [
    wp.to_torch(x) for x in (data.qpos, data.qvel, data.ctrl, data.qacc_warmstart)
]
fr = wp.to_torch(model.geom_friction)


def zeros(*size):
    return t.zeros(size, device=dev)


params = zeros(pop, 1130)
c = zeros(n, 9)
iq, prev, z1, z2, dist, last, cmd = [zeros(n, 2) for _ in range(7)]
ref, yref, brake, brake_v, x0, start, pitch_del, rate_del, distance = [
    zeros(n) for _ in range(9)
]
acc = zeros(n, 12)
alive = zeros(n)
sign = t.ones(19, device=dev)
sign[[0, 3, 5, 6, 7, 8, 9, 11, 12, 13, 14, 15, 16, 18]] = -1
phase_sign = t.tensor([1.0, -1.0], device=dev)


def pitch():
    a, b, y, z = q[:, 3:7].T
    return t.asin((2 * (a * y - z * b)).clamp(-1, 1))


def reset(j, rng):
    a = np.zeros((trials, 9), "f")
    a[:, 0] = rng.uniform(0.86, 1.09, trials)
    a[:, 1] = rng.uniform(0.84, 1.06, trials)
    a[:, 2] = rng.uniform(0.18, 0.76, trials)
    a[:, 3] = rng.uniform(-0.028, 0.028, trials)
    a[:, 4] = rng.uniform(0.12, 0.75, trials)
    a[:, 5] = rng.uniform(0.032, 0.09, trials)
    a[:, 6] = rng.uniform(-3, 3, trials)
    a[:, 7] = rng.uniform(7.4, 8.24, trials)
    a[:, 8] = rng.uniform(0.35, 0.99, trials)
    if correction:
        a[:, 3] = rng.uniform(-0.045, 0.038, trials)
        a[:2, 3] = [-0.045, 0.033]
        a[-2:, 8] = [rng.uniform(0.53, 0.72), rng.uniform(0.54, 0.8)]
    c.copy_(t.as_tensor(a, device=dev).repeat(pop, 1))
    fr[:, 0, 0] = c[:, 8]
    init = rng.uniform(-0.045, 0.045, trials)
    init[1] = rng.choice([-1, 1]) * rng.uniform(0.17, 0.40)
    init[-2:] = [1.071, -0.961]
    if correction:
        init[:2] = 0.0
    q.zero_()
    v.zero_()
    ctrl.zero_()
    warm.zero_()
    # 使用相同接触初态；每个体均先静置，再由策略接管。
    for k, angle in enumerate(init):
        cpu = mj.MjData(m)
        cpu.qpos[2] = 0.03245
        cpu.qpos[3] = math.cos(angle / 2)
        cpu.qpos[5] = math.sin(angle / 2)
        if k >= 6:
            mj.mj_step(m, cpu, nstep=180)
        q[k::trials] = t.as_tensor(cpu.qpos, dtype=t.float32, device=dev)
    for x in (
        iq,
        prev,
        z1,
        z2,
        dist,
        last,
        cmd,
        acc,
        brake,
        brake_v,
        yref,
        distance,
        rate_del,
    ):
        x.zero_()
    pitch_del.copy_(pitch())
    ref.copy_(0.0325 * (q[:, 7:9].mean(1) + pitch_del + c[:, 3]))
    x0.copy_(ref)
    alive.fill_(1)


def step():
    a, b, y, z = q[:, 3:7].T
    yaw = t.atan2(2 * (a * z + b * y), 1 - 2 * (z * z + y * y))
    roll = t.atan2(2 * (a * b + y * z), 1 - 2 * (b * b + y * y))
    if correction:
        roll = roll + 0.112
    p = pitch_del + c[:, 3]
    speed = 0.0325 * (v[:, 6:8].mean(1) + rate_del)
    true_v = v[:, 0] * yaw.cos() + v[:, 1] * yaw.sin()
    x = 0.0325 * (q[:, 7:9].mean(1) + p)
    f, w = cmd.T
    moving = f != 0
    ref.copy_(t.where(moving, ref + 0.005 * f, t.where(brake > 0, x, ref)))
    brake.copy_(moving | ((brake > 0) & (abs(speed) >= 0.03) & (brake_v * speed > 0)))
    brake_v.copy_(t.where(moving, speed, brake_v))
    yref.add_(0.005 * w)
    dy = yref - yaw
    obs = t.column_stack(
        (
            5 * p.sin(),
            -5 * roll.sin() * p.cos(),
            roll.cos() * p.cos(),
            rate_del * 0.5,
            v[:, 3] * 0.5,
            v[:, 5] * 0.5,
            speed / 0.3,
            (v[:, 7] - v[:, 6]) * 0.08,
            (ref - x) * 4,
            dy.sin(),
            dy.cos(),
            f / 0.4,
            w / 1.6,
            iq * 0.25,
            last * 0.25,
            (c[:, 7] - 7.5) / 1.5,
            (speed - f) / 0.4,
        )
    ).clamp(-5, 5)
    h = t.cat((obs.view(pop, trials, 19), (sign * obs).view(pop, trials, 19)), 1)
    offset = 0
    for size, width in [(19, 24), (24, 24), (24, 2)]:
        weight = params[:, offset : offset + size * width].view(pop, width, size)
        offset += size * width
        h = t.bmm(h, weight.transpose(1, 2)) + params[:, None, offset : offset + width]
        offset += width
        if width == 24:
            h = t.nn.functional.silu(h)
    u = 4 * t.tanh(0.5 * (h[:, :trials] - h[:, trials:])).reshape(n, 2)
    cost = (
        2.1 * t.tanh(((true_v - f) / 0.16) ** 2)
        + 1.35 * t.tanh(((v[:, 5] - w) / 0.85) ** 2)
        + 1.9 * t.tanh((p / 0.19) ** 2)
        + 0.65 * t.tanh(((ref - x) / 0.1) ** 2)
        + 0.55 * t.tanh((dy / 0.28) ** 2)
        + 0.10 * iq.square().sum(1)
        + 0.23 * (u - last).square().sum(1)
        + 0.38 * t.tanh(((true_v - speed) / 0.13) ** 2)
    )
    alive.mul_((p.abs() < 1.37) & (roll.abs() < 0.85))
    acc.add_(
        t.stack(
            (
                (7.2 - cost) * alive,
                alive,
                f * true_v,
                f * f,
                w * v[:, 5],
                w * w,
                true_v * 0.005,
                f * 0.005,
                p.abs(),
                true_v**2,
                iq.square().sum(1),
                (u - last).square().sum(1),
            ),
            dim=1,
        )
    )
    last.copy_(u)
    for j in range(5):
        om = v[:, 6:8]
        res = (om - prev) * (1000 / 440) - iq
        prev.copy_(om)
        alpha = 0.0062831853 * (25 + 40 * (om.abs() * 2).clamp_max(1))
        k = alpha / (1 + alpha)
        z1.add_(k * (res - z1))
        z2.add_(k * (z1 - z2))
        dist.add_(k * (z2 - dist))
        req = t.where(u == 0, u, u + (-0.65 * dist).clamp(-0.24, 0.24))
        cap = 0.48 * c[:, 7, None]
        req = t.minimum(
            t.maximum(req, (-cap - 0.00788 * om) / 0.09), (cap - 0.00788 * om) / 0.09
        ).clamp(-6, 6)
        span = 1 - c[:, 2, None] if j == 0 else 1.0
        nxt = req + (iq - req) * (
            t.exp(-span / 0.31831) if j == 0 else math.exp(-1 / 0.31831)
        )
        mean = iq * (1 - span) + req * span + (iq - nxt) * 0.31831
        iq.copy_(nxt)
        arg = 14 * q[:, 7:9] + c[:, 6, None] * phase_sign
        cog = c[:, 4, None] * (
            0.13 * arg.sin() + 0.08 * (2 * arg + 0.65).sin() + 0.035 * (6 * arg).sin()
        )
        effort = mean * c[:, 0, None]
        effort[:, 0].mul_(c[:, 1])
        ctrl.copy_(
            0.01181419 * (effort - cog - c[:, 5, None] * (8 * om).tanh() - 0.001 * om)
        )
        mw.step(model, data)
        if j == 0:
            pitch_del.copy_(pitch())
            rate_del.copy_(v[:, 4])


def train(seed, iterations):
    rng = np.random.default_rng(seed)
    base = json.loads(Path("r15.json").read_text())
    center = np.concatenate(
        [np.array(v, "f").ravel() for k, v in base.items() if k != "logstd"]
    )
    sigma = np.full_like(center, 0.009)
    sigma[-50:] = 0.016
    if correction:
        center = np.load("fast.npy" if seed == 601 else "seed.npy")
        original = center.copy()
        center = np.zeros(15, dtype="f")
        sigma = np.full_like(center, 0.12)
        sigma[6] = 0.38
    folder = Path(f"gpu{seed}")
    folder.mkdir(exist_ok=True)
    params.copy_(t.as_tensor(original if correction else center, device=dev))
    reset(0, rng)
    step()
    t.cuda.synchronize()
    graph = t.cuda.CUDAGraph()
    with t.cuda.graph(graph, stream=stream):
        wp.capture_begin(external=True)
        step()
        wp.capture_end()
    start_time = time.monotonic()
    work = 0
    first = 0
    if "--resume" in sys.argv:
        with np.load(folder / "latest.npz") as saved:
            center, sigma = saved["center"], saved["sigma"]
            rng.bit_generator.state = json.loads(str(saved["rng"]))
            first = int(saved["next_generation"])
    for j in range(first, iterations):
        reset(j, rng)
        noise = rng.standard_normal((pop // 2, len(center)), dtype="f")
        batch = center + np.concatenate([noise, -noise]) * sigma
        batch[0] = center
        if correction:
            batch = batch.clip(-0.55, 0.55)
            batch[:, 6] = np.clip(
                center[6] + noise.repeat(2, axis=0)[:, 6] * sigma[6], -0.4, 1.6
            )
            batch[0] = center
            network = np.repeat(original[None, :], pop, axis=0)
            network[:, :456].reshape(pop, 24, 19)[:] *= np.exp(
                batch[
                    :,
                    None,
                    [0, 1, 1, 2, 1, 3, 4, 5, 6, 7, 7, 8, 9, 10, 10, 11, 11, 12, 13],
                ]
            )
            network[:, -50:-2] *= np.exp(batch[:, 14:15])
        else:
            network = batch
        params.copy_(t.as_tensor(network, device=dev))
        horizon = 600
        requests = np.zeros((horizon, trials, 2), "f")
        requests[60:420, 2, 0] = rng.uniform(0.12, 0.24)
        requests[70:440, 3, 1] = rng.uniform(0.5, 1.1)
        requests[80:500, 4, 0] = 0.14 * np.sign(
            np.sin(np.arange(420) * 0.005 * rng.uniform(7, 14))
        )
        requests[40:410, 5, 0] = 0.065
        requests[100:330, 5, 1] = -0.41
        requests[370:490, 6:, 0] = 0.11
        if seed == 601:
            for k in (1, 4):
                duration = rng.integers(27, 42) if k == 1 else rng.integers(43, 63)
                requests[60:480, k, 0] = (0.055 if k == 1 else 0.14) * np.where(
                    np.arange(420) // duration % 2, 1.0, -1.0
                )
        requests *= rng.choice([-1, 1], (1, trials, 1))
        controls = t.as_tensor(requests, device=dev)
        t.cuda.synchronize()
        for i in range(0, horizon, 4):
            begin = time.monotonic()
            for k in range(i, i + 4):
                cmd.view(pop, trials, 2).copy_(controls[k])
                graph.replay()
            stream.synchronize()
            elapsed = time.monotonic() - begin
            work += elapsed
            time.sleep(elapsed * (1 / duty - 1))
        a = acc.cpu().numpy()
        vg = np.where(a[:, 3] > 0, a[:, 2] / np.maximum(0.00001, a[:, 3]), 1)
        wg = np.where(a[:, 5] > 0, a[:, 4] / np.maximum(0.00001, a[:, 5]), 1)
        scores = (
            a[:, 0] / horizon
            - 4 * (1 - a[:, 1] / horizon)
            - 1.7 * np.minimum((vg - 1) ** 2, 2)
            - 0.7 * np.minimum((wg - 1) ** 2, 2)
            - 0.55 * np.tanh(((a[:, 6] - a[:, 7]) / 0.09) ** 2)
            - 1.2 * (abs(pitch().cpu().numpy()) > 0.35)
        )
        if correction:
            scores -= np.tile([4.0, 4.0, 1.0, 1.0, 1.0, 1.0, 0.1, 0.1], pop) * np.tanh(
                ((a[:, 6] - a[:, 7]) / 0.055) ** 2
            )
            scores -= 0.3 * np.minimum(a[:, 11] / horizon, 4)
        if seed == 601:
            weight = np.tile([0, 1, 0, 0, 1, 0, 0, 0], pop)
            scores -= weight * (
                4 * np.minimum((vg - 0.82) ** 2, 2.4) + 2 * np.clip(-vg, 0, 1)
            )
            scores -= np.tile([0, 0, 2, 0, 0, 2, 0, 0], pop) * np.minimum(
                (vg - 1) ** 2, 1.0
            )
        scores = np.nan_to_num(scores, nan=-20).reshape(pop, trials)
        objective = scores.mean(1) + 0.08 * scores.min(1)
        ids = objective.argsort()[::-1][:7]
        elite = batch[ids]
        weights = np.exp(-np.arange(7) / 3)
        weights /= weights.sum()
        mean = weights @ elite
        center += 0.61 * (mean - center)
        sigma += 0.24 * (
            np.maximum(0.002, (weights @ (elite - mean) ** 2) ** 0.5) - sigma
        )
        np.savez(
            folder / f"g{j:03}.npz",
            center=network[0] if correction else center,
            winner=network[ids[0]],
            sigma=sigma,
            scores=scores,
            vg=vg,
            wg=wg,
        )
        np.savez(
            folder / "next.npz",
            center=center,
            sigma=sigma,
            next_generation=j + 1,
            rng=json.dumps(rng.bit_generator.state),
        )
        (folder / "next.npz").replace(folder / "latest.npz")
        sec = time.monotonic() - start_time
        print(
            "GEN",
            seed,
            j,
            float(objective[0]),
            float(objective.max()),
            round(sec, 2),
            round(work / sec, 3),
            int(t.cuda.max_memory_allocated() / 1048576),
            int(wp.to_torch(data.overflow).max()),
            flush=True,
        )


with t.cuda.stream(stream), wp.ScopedStream(wp.stream_from_torch(stream)):
    train(int(sys.argv[1]), int(sys.argv[2]))
