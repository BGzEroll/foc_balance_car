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
audit = sys.argv[1] == "audit"
dev = "cuda"
pop = 1 if audit else 48
trials = 8
n = pop * trials
m = mj.MjModel.from_xml_path("fitted.xml")
m.opt.iterations = 18
m.opt.gravity[2] = -9.81
model = mw.put_model(m, batch_sizes={"geom_friction": n})
data = mw.make_data(m, nworld=n, nconmax=24, njmax=96)
q, v, ctrl, warm = [
    wp.to_torch(x) for x in (data.qpos, data.qvel, data.ctrl, data.qacc_warmstart)
]
fr = wp.to_torch(model.geom_friction)


def zeros(*size):
    return t.zeros(size, device=dev)


params = zeros(pop, 1130)
c = zeros(n, 10)
delayed = zeros(n, 6)
external = zeros(n, 2)
force_open = zeros(n)
trace = zeros(n, 33)
inputs = zeros(n, 19)
time_s = zeros(n)
physical_x = zeros(n)
capture = zeros(n)
first_pitch = zeros(n)
force = wp.to_torch(data.xfrc_applied)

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
    a = np.zeros((trials, 10), "f")
    a[:, 0] = rng.uniform(0.86, 1.09, trials)
    a[:, 1] = rng.uniform(0.84, 1.06, trials)
    a[:, 2] = rng.uniform(0.18, 0.76, trials)
    a[:, 3] = rng.uniform(-0.028, 0.028, trials)
    a[:, 4] = rng.uniform(0.12, 0.75, trials)
    a[:, 5] = rng.uniform(0.032, 0.09, trials)
    a[:, 6] = rng.uniform(-3, 3, trials)
    a[:, 7] = rng.uniform(7.4, 8.24, trials)
    a[:, 8] = rng.uniform(0.35, 0.99, trials)
    if not audit:
        a[:, 3] = rng.uniform(-0.045, 0.038, trials)
        a[:2, 3] = [-0.045, 0.033]
        a[-2:, 8] = [rng.uniform(0.53, 0.72), rng.uniform(0.54, 0.8)]
    a[:, 9] = rng.uniform(3, 10, trials)
    if audit:
        a[:] = [0.95, 1, 0.5, 0.012, 0.18, 0.075, 1.2, 8.15, 0.68, 5]
    c.copy_(t.as_tensor(a, device=dev).repeat(pop, 1))
    fr[:, 0, 0] = c[:, 8]
    init = rng.uniform(-0.045, 0.045, trials)
    init[1] = rng.choice([-1, 1]) * rng.uniform(0.17, 0.40)
    init[-2:] = [1.071, -0.961]
    if not audit:
        init[:2] = 0.0
    if audit:
        init[:] = [0, 0, 0.03, 0.03, -0.02, -0.02, 1.071, -0.961]
    time_s.zero_()
    physical_x.zero_()
    external.zero_()
    force_open.zero_()
    force.zero_()
    capture.fill_(1)
    capture.view(pop, trials)[:, -2:] = 0
    q.zero_()
    v.zero_()
    ctrl.zero_()
    warm.zero_()
    # 使用相同接触初态；每个体均先静置，再由策略接管。
    for k, angle in enumerate(init):
        m.geom_friction[0, 0] = float(a[k, 8])
        cpu = mj.MjData(m)
        cpu.qpos[2] = 0.03245
        cpu.qpos[3] = math.cos(angle / 2)
        cpu.qpos[5] = math.sin(angle / 2)
        if k >= 6:
            mj.mj_step(m, cpu, nstep=180)
        cpu.qvel[4] = 0
        v[k::trials] = t.as_tensor(cpu.qvel, dtype=t.float32, device=dev)
        warm[k::trials] = t.as_tensor(cpu.qacc_warmstart, dtype=t.float32, device=dev)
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
    first_pitch.copy_(pitch_del + c[:, 3])
    delayed.copy_(sense())
    ref.copy_(0.0325 * (q[:, 7:9].mean(1) + pitch_del + c[:, 3]))
    x0.copy_(ref)
    alive.fill_(1)


def sense():
    a, b, y, z = q[:, 3:7].T
    roll = t.atan2(2 * (a * b + y * z), 1 - 2 * (b * b + y * y))
    p = pitch()
    cr, sr = roll.cos(), roll.sin()
    yaw = t.atan2(2 * (a * z + b * y), 1 - 2 * (z * z + y * y))
    yr = (sr * v[:, 4] + cr * v[:, 5]) / p.cos().clamp_min(0.2)
    return t.stack(
        (
            p,
            cr * v[:, 4] - sr * v[:, 5],
            (sr * p.cos()).clamp(-1, 1).asin(),
            v[:, 3],
            yaw,
            yr,
        ),
        1,
    )


def step():
    true = sense()
    yaw = delayed[:, 4]
    roll = delayed[:, 2] + 0.113
    p = delayed[:, 0] + c[:, 3] * t.exp(-(time_s - 0.004).clamp_min(0) / c[:, 9])
    rate_del.copy_(delayed[:, 1])
    speed = 0.0325 * (v[:, 6:8].mean(1) + rate_del)
    true_v = v[:, 0] * true[:, 4].cos() + v[:, 1] * true[:, 4].sin()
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
            delayed[:, 3] * 0.5,
            delayed[:, 5] * 0.5,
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
    u = t.where(force_open[:, None] > 0, external, u)
    capture.copy_(
        t.maximum(capture, ((p.abs() < 0.21) & (rate_del.abs() < 3.5)).float())
    )
    fail = (capture == 0) & (
        (p.abs() > 1.25)
        | (time_s > 1.1001)
        | ((time_s > 0.4501) & (p.abs() > first_pitch.abs() - 0.1))
    )
    if audit:
        trace[:, :24].copy_(
            t.column_stack(
                (
                    time_s,
                    cmd,
                    p,
                    rate_del,
                    yaw,
                    delayed[:, 5],
                    x,
                    speed,
                    v[:, 6:8],
                    u,
                    iq,
                    dist,
                    physical_x,
                    true_v,
                    true[:, 0],
                    true[:, 5],
                    t.zeros_like(p),
                    capture,
                    fail,
                )
            )
        )
        trace[:, 30:32].copy_(t.stack((ref, yref), 1))
        inputs.copy_(obs)
    cost = (
        2.1 * t.tanh(((true_v - f) / 0.16) ** 2)
        + 1.35 * t.tanh(((true[:, 5] - w) / 0.85) ** 2)
        + 1.9 * t.tanh((true[:, 0] / 0.19) ** 2)
        + 0.65 * t.tanh(((ref - x) / 0.1) ** 2)
        + 0.55 * t.tanh((dy / 0.28) ** 2)
        + 0.10 * iq.square().sum(1)
        + 0.23 * (u - last).square().sum(1)
        + 0.38 * t.tanh(((true_v - speed) / 0.13) ** 2)
    )
    alive.mul_(
        ~fail & (true[:, 0].abs() < 1.37) & (true[:, 2].abs() < 0.85) & (q[:, 2] < 0.15)
    )
    acc.add_(
        t.stack(
            (
                (7.2 - cost) * alive,
                alive,
                f * true_v,
                f * f,
                w * true[:, 5],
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
    for j in range(5):
        om = v[:, 6:8]
        res = (om - prev) * (1000 / 440) - iq
        prev.copy_(om)
        alpha = 0.0062831853 * (25 + 40 * (om.abs() * 2).clamp_max(1))
        k = alpha / (1 + alpha)
        z1.add_(k * (res - z1))
        z2.add_(k * (z1 - z2))
        dist.add_(k * (z2 - dist))
        cap = 0.48 * c[:, 7, None]
        mean = 0
        for raw, span in (
            [(last, c[:, 2, None]), (u, 1 - c[:, 2, None])] if j == 0 else [(u, 1.0)]
        ):
            req = t.where(raw == 0, raw, raw + (-0.65 * dist).clamp(-0.24, 0.24))
            req = t.minimum(
                t.maximum(req, (-cap - 0.00788 * om) / 0.09),
                (cap - 0.00788 * om) / 0.09,
            ).clamp(-6, 6)
            nxt = req + (iq - req) * (
                t.exp(-span / 0.31831) if j == 0 else math.exp(-1 / 0.31831)
            )
            mean = mean + req * span + (iq - nxt) * 0.31831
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
            delayed.copy_(sense())
        if audit:
            a, b, y, z = q[:, 3:7].T
            heading = t.atan2(2 * (a * z + b * y), 1 - 2 * (z * z + y * y))
            physical_x.add_(0.001 * (v[:, 0] * heading.cos() + v[:, 1] * heading.sin()))
    last.copy_(u)
    time_s.add_(0.005)


def pause(t0):
    t.cuda.synchronize()
    end = time.perf_counter()
    spans.append((t0, end))
    time.sleep((end - t0) * (1 / duty - 1))


spans = []


def check(graph, rng):
    for mode in ["open", "closed"]:
        start_t = time.perf_counter()
        reset(0, rng)
        force_open.fill_(int(mode == "open"))
        pause(start_t)
        tr = []
        obs = []
        contacts = []
        commands = np.load("commands.npy")
        req = np.load("open.npy")
        for i in range(len(commands)):
            ts = time.perf_counter()
            cmd.copy_(t.as_tensor(commands[i], device=dev))
            external.copy_(t.as_tensor(req[i], device=dev))
            force[:, 1, 0].fill_(0.7 if 64 <= i < 72 else 0)
            graph.replay()
            tr.append(trace.cpu().numpy().copy())
            obs.append(inputs.cpu().numpy().copy())
            contacts.append(int(wp.to_torch(data.nacon).sum()))
            pause(ts)
        np.savez_compressed(mode + ".npz", trace=tr, obs=obs, contacts=contacts)
        print(mode, "overflow", int(wp.to_torch(data.overflow).max()), flush=True)


def train(seed, iterations):
    rng = np.random.default_rng(seed)
    center = np.load("policy555.npy")
    sigma = np.full_like(center, 0.0028)
    sigma[-2:] = 0
    folder = Path(f"gpu{seed}")
    folder.mkdir(exist_ok=True)
    params.copy_(t.as_tensor(center, device=dev))
    reset(0, rng)
    step()
    t.cuda.synchronize()
    graph = t.cuda.CUDAGraph()
    with t.cuda.graph(graph, stream=stream):
        wp.capture_begin(external=True)
        step()
        wp.capture_end()
    t.cuda.synchronize()
    time.sleep(0.15)
    if audit:
        return check(graph, rng)
    start_time = time.monotonic()
    work = 0
    first = 0
    if "--resume" in sys.argv:
        with np.load(folder / "latest.npz") as saved:
            center, sigma = saved["center"], saved["sigma"]
            rng.bit_generator.state = json.loads(str(saved["rng"]))
            first = int(saved["next_generation"])
    for j in range(first, iterations):
        ts = time.perf_counter()
        reset(j, rng)
        noise = rng.standard_normal((pop // 2, len(center)), dtype="f")
        batch = center + np.concatenate([noise, -noise]) * sigma
        batch[0] = center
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
        pause(ts)
        for i in range(0, horizon, 2):
            begin = time.monotonic()
            for k in range(i, i + 2):
                cmd.view(pop, trials, 2).copy_(controls[k])
                graph.replay()
            stream.synchronize()
            spans.append((begin, time.monotonic()))
            elapsed = time.monotonic() - begin
            work += elapsed
            time.sleep(elapsed * (1 / duty - 1))
        a = acc.cpu().numpy()
        if not np.isfinite(a).all() or int(wp.to_torch(data.overflow).max()):
            raise RuntimeError("invalid Warp batch")
        print("effective", j, int(a[:, 1].sum()), "slot", n * horizon, flush=True)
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
        if not audit:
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
        sigma[-2:] = 0
        np.savez(
            folder / f"g{j:03}.npz",
            center=network[0],
            winner=network[ids[0]],
            sigma=sigma,
            scores=scores,
            domain=c[:trials].cpu().numpy(),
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
    try:
        train(0 if audit else int(sys.argv[1]), 0 if audit else int(sys.argv[2]))
    finally:
        np.savetxt(sys.argv[1] + ".time", np.array(spans), fmt="%.7f")
