"""生成台架配置文件。每个标签保留在 npz 文件名中。"""


def config(k, limit=0.35, quiet=35, moving=55, switch=0.5, b=440):
    return f"DOB {k / 100:g} {limit:g} {quiet:g} {moving:g} {switch:g} {b:g}"


def trial(label, w, l, r, f, ms, d=0, hz=200, load=0, kib=1, mix=0):
    if d is None:
        d = (ms + 99) // 100
    return f"{label} LAB {w} {l:g} {r:g} {f:g} {ms} {d} {hz} {load} {kib} {mix}"


def screen():
    for k in (0, 25, 45, 15, 55, 35, 65):
        yield config(k)
        yield trial(f"p{k}", 6, 1, -1, 1, 5400, 54)
        yield trial(f"s{k}", 4, 0.5, -0.5, 1, 3600, 36)
        yield trial(f"r{k}", 5, -1, 1, 1, 2600, 26)
        yield trial(f"z{k}", 1, -0.08, 0.08, 1, 360, 4)
        yield trial(f"m{k}", 10, 0.10, -0.10, 1, 350, 4)
        yield trial(f"x{k}", 0, -0.10, 0.10, 4, 1200, 12)


if __name__ == "__main__":
    for x in screen():
        print(x)


def poles():
    for n, (q, m, v, b) in enumerate(
        [
            (35, 55, 0.5, 440),
            (25, 55, 0.5, 440),
            (30, 70, 1.0, 440),
            (25, 65, 0.5, 440),
            (35, 75, 0.5, 440),
            (45, 45, 0.5, 440),
            (30, 70, 0.25, 440),
            (30, 60, 0.5, 420),
            (30, 60, 0.5, 440),
            (30, 60, 0.5, 460),
        ]
    ):
        key = f"o{n}_"
        yield config(65, 0.24, q, m, v, b)
        yield trial(key + "v", 4, 0.5, -0.5, 1, 2550, 32)
        yield trial(key + "r", 5, 0.6, -0.6, 1, 2050, 30)
        yield trial(key + "n", 0, 0.00001, -0.00001, 5, 950, 14)


def joint():
    settings = [
        (0, 0.35, 35, 55, 0.5, 440),
        (25, 0.35, 35, 55, 0.5, 440),
        (60, 0.20, 30, 60, 0.5, 440),
        (65, 0.24, 25, 65, 0.5, 440),
        (65, 0.24, 30, 70, 0.25, 440),
        (70, 0.24, 30, 65, 0.5, 440),
        (62, 0.24, 30, 60, 0.5, 420),
        (65, 0.27, 30, 65, 0.5, 440),
        (55, 0.24, 25, 65, 0.5, 440),
    ]
    for idx, params in enumerate(settings):
        yield config(*params)
        for name, w, l, r, f, ms in [
            ("lo", 4, 0.1, -0.1, 1, 3200),
            ("hi", 4, -0.5, 0.5, 1, 2500),
            ("flip", 5, 0.5, -0.5, 1.25, 2400),
            ("tiny", 3, 0.12, -0.12, 2, 1000),
            ("ramp", 7, 0.48, -0.48, 1, 2600),
        ]:
            yield trial(f"j{idx}_{name}", w, l, r, f, ms, int(ms / 85))


def adc_checks():
    yield config(0)
    for i in range(10):
        yield trial(f"zero{i}", 0, 0, 0, 4, 115, 1)
    for i, (l, r) in enumerate([(0.4, 0), (0, 0.4), (0.4, -0.4), (1.0, 1.0)]):
        yield trial(f"move{i}", 0, l, r, 12, 115, 1)
    yield trial("hot3", 0, 2.8, -2.8, 1, 2000, 20)
    yield "OFF"
    for n in range(3):
        for j, (div, sample, order) in enumerate(
            [(0, 2, 0), (0, 2, 1), (0, 2, 2), (0, 3, 0), (0, 4, 0), (1, 2, 0), (0, 1, 0)]
        ):
            yield f"off{n}_{j} STATIC {div} {sample} {order}"
    for old in (1, 0):
        for mag in (0.45, 0.47, 0.475, 0.478, 0.48):
            yield f"angle{old}_{int(mag * 1000)} MAP {mag} {old}"


def repeat():
    sets = [(0, 0.35, 35, 55), (25, 0.35, 35, 55), (65, 0.24, 25, 65), (70, 0.24, 30, 65), (65, 0.2, 30, 65)]
    for rep in range(2):
        for j in [0, 3, 1, 2, 4] if rep == 0 else [2, 1, 4, 3, 0]:
            yield config(*sets[j])
            key = f"u{rep}{j}_"
            sign = 1 - 2 * rep
            yield trial(key + "v", 4, 0.2 * sign, -0.2 * sign, 1, 3200, 34)
            yield trial(key + "r", 5, 0.6 * sign, -0.6 * sign, 1, 2400, 26)
            yield trial(key + "p", 6, sign, -sign, 1, 5400, 54)
            if not rep:
                for code in [1, 10, 13]:
                    yield trial(key + f"near{code}", code, 0.13, -0.13, 1, 350, 4)
                yield trial(key + "z", 0, 0, 0, 1, 920, 10)
        yield config(0)
        yield trial(f"equal{rep}", 6, 1.58 * sign, -1.58 * sign, 1, 5400, 54)


def checks():
    yield config(0)
    for n, (mode, phase, order) in enumerate(
        [(3, 1600, 1), (1, 1600, 1), (1, 1600, 2), (2, 1600, 1), (3, 1920, 1), (3, 1600, 1)]
    ):
        yield f"MODE 1 {mode} 1"
        yield f"PHASE {phase}"
        yield trial("hist" + str(n), 14, 0, 0, order, 4200, 1)
    yield "SYNC"
    yield "OFF"
    for old in (1, 0):
        for mag in (0.45, 0.47, 0.475, 0.478, 0.48):
            yield f"angle{old}_{int(mag * 1000)} MAP {mag} {old}"
    for i in range(4):
        yield f"angle0r{i}_480 MAP .48 0"


final = (65, 0.24, 25, 65)
arms = [(0, 0.35, 35, 55), (25, 0.35, 35, 55), final]


def motion():
    # 同一 PI、相反方向配对，轮换组序。单轮实测用独立电流脉冲。
    for j in [1, 2, 0]:
        yield config(*arms[j])
        for i, amplitudes in enumerate([(0.18, 0), (0, -0.18), (-0.18, 0), (0, 0.18)]):
            yield trial(f"single{j}_{i}", 1, *amplitudes, 1, 380, 4)
        yield trial(f"still{j}", 0, 0, 0, 1, 3000, 30)
        yield trial(f"micro{j}", 2, 0.04, -0.04, 8, 1800, 18)
        yield trial(f"cross{j}", 3, 0.22, -0.22, 2, 2000, 20)
        yield trial(f"wave{j}", 0, -0.16, 0.16, 3, 2000, 20)
    for rep in range(2):
        sign = 1 - 2 * rep
        for n in range(7):
            v = [0.05, 0.1, 0.2, 0.5, 1, 2, 5][n]
            for j in [2, 0, 1] if (rep + n) % 2 else [1, 0, 2]:
                yield config(*arms[j])
                ms = [5200, 5200, 4800, 14200, 8000, 4800, 3500][n]
                stride = (ms + 98) // 99 if ms <= 6000 else 25
                yield trial(f"v{j}_{n}_{rep}", 4, sign * v, -sign * v, 1, ms, stride)
            if n == 2:
                for j in [0, 2, 1]:
                    yield config(*arms[j])
                    yield trial(f"p{j}_{rep}", 6, sign, -sign, 1, 5400, 54)
                    yield trial(f"b{j}_{rep}", 7, 0.5 * sign, -0.5 * sign, 1, 5200, 52)
                    yield trial(f"r{j}_{rep}", 5, 0.6 * sign, -0.6 * sign, 1, 4800, 48)
    yield "SYNC"


def full():
    yield config(*final)
    for n, v in enumerate([0.05, 0.1]):
        for rep in range(2):
            sp = v * (1 - 2 * rep)
            yield trial(f"round{n}_{rep}", 4, sp, -sp, 1, 136000 if n == 0 else 68500, 200 if n == 0 else 100)
            yield "SYNC"


def regression():
    for k, params in enumerate(arms):
        yield config(*params)
        for n, v in enumerate([0.1, 0.5]):
            yield trial(f"vel{k}_{n}", 4, -v, v, 1, 5000, 50)
        yield trial(f"hold{k}", 2, 0.05, -0.05, 2, 4000, 40)
        if k == 1:
            yield trial("history", 2, 0.20, -0.20, 2, 5000, 50)
        yield f"step{k} STEP"
        if k:
            yield f"sweep{k} CURRENT Q"
        yield trial(f"start{k}", 6, 1, -1, 1, 5400, 54)
        yield trial(f"reverse{k}", 5, -0.5, 0.5, 1.25, 4800, 48)
        yield trial(f"micro{k}", 0, 0.10, -0.10, 4, 2000, 20)
    yield config(0)
    yield "probe CURRENT Q"
    yield "dprobe CURRENT D"
    for key, hz, work, l, r in [
        ("left", 200, 0, 0.3, 0),
        ("right", 200, 0, 0, -0.3),
        ("same", 200, 0, 0.3, 0.3),
        ("other", 200, 3000, 0.3, -0.3),
        ("asym", 250, 1000, -0.2, 0.35),
        ("fast", 500, 0, 0.08, -0.1),
        ("slow", 100, 0, -0.15, 0.15),
    ]:
        yield trial("path" + key, 11, l, r, 1, int(760000 / hz), 1, hz, work, 16)
    yield trial("hot", 0, 2.8, -2.8, 1, 2000, 20)
    yield config(*final)
    for idx, (us, kib, mix) in enumerate(
        [
            (0, 1, 0),
            (1000, 16, 0),
            (2000, 16, 0),
            (3000, 16, 0),
            (3500, 16, 0),
            (4000, 16, 0),
            (4250, 16, 0),
            (2000, 64, 1),
            (3000, 128, 0),
            (2000, 128, 1),
        ]
    ):
        yield trial("load" + str(idx), 0, 0.24, -0.24, 4, 5000, 0, 200, us, kib, mix)
    yield "SYNC"
    yield trial("endurance", 0, 0.30, -0.30, 4, 115000, 0, 200, 3000, 16)
    yield "SYNC"
    yield "LOSS"


def edge_scan():
    yield config(0)
    for j, t in enumerate((1600, 1440, 1520, 1680, 1760, 1840, 1920, 1600)):
        yield "PHASE " + str(t)
        yield trial(f"hist{t}_{j}", 14, 0, 0, 1, 3000, 1)
    yield "SYNC"


def matched():
    for rep in range(2):
        sign = 1 if rep == 0 else -1
        for n, amp in enumerate([0.1, 0.15, 0.2]):
            # 两种无补偿对照取前轮数据决定的相近峰值和平台电流。
            levels = [(2, amp), (0, [0.23, 0.32, 0.36][n]), (1, amp), (0, amp), (0, [0.20, 0.29, 0.31][n])]
            for j, (arm, u) in enumerate(levels[::sign]):
                yield config(*arms[arm])
                yield trial(f"pair{rep}_{n}_{j}", 16, sign * u, -sign * u, 1, 3300, 30)
    yield "SYNC"


def placement():
    # 同一目标周期，核对任务异步定时和等待最新 ESKF 发布两条调用路径。
    yield config(0)
    for us in [0, 3000]:
        for w in [11, 15]:
            yield trial(f"sync{us}_{w}", w, 0.30, -0.30, 1, 3900, 1, 200, us, 16)


def spatial():
    for n in range(2):
        for sign in (1, -1):
            for j in (0, 2):
                yield config(*arms[j])
                yield trial(f"space{j}_{n}_{sign}", 4, 1.35 * sign, -1.35 * sign, 1, 5600, 51)


def inertia_check():
    for rep, sign in enumerate((1, -1)):
        for b in [400, 440, 420] if rep == 0 else [420, 440, 400]:
            yield config(65, 0.24, 25, 65, 0.5, b)
            yield trial(f"ic{rep}_{b}_v", 4, 0.3 * sign, -0.3 * sign, 1, 3200, 34)
            yield trial(f"ic{rep}_{b}_r", 5, 0.7 * sign, -0.7 * sign, 1, 2500, 25)
    yield "SYNC"


def alarm_check():
    yield "RES"
    yield "PROFILE"
    yield config(0)
    yield trial("bare", 0, 0.2, -0.2, 4, 12000)
    yield "probe CURRENT Q"
    yield "dprobe CURRENT D"
    yield from placement()
    for j, setting in enumerate(arms):
        yield config(*setting)
        yield f"step{j} STEP"
        if j == 1:
            yield "sweep1 CURRENT Q"
        yield trial("speed" + str(j), 4, 0.5, -0.5, 1, 4800, 48)
        yield trial("pulse" + str(j), 6, -1, 1, 1, 5400, 54)
        yield trial("flip" + str(j), 5, 0.6, -0.6, 1, 3200, 32)
    yield "sweep2 CURRENT Q"
    yield trial("hot", 0, 2.5, -2.5, 1.25, 2400, 24)
    yield trial("roundcheck", 4, -0.1, 0.1, 1, 68000, 100)
    for j, (us, kib, mix) in enumerate(
        [
            (1000, 16, 0),
            (2000, 16, 0),
            (3500, 16, 0),
            (4000, 16, 0),
            (2000, 64, 1),
            (3000, 128, 0),
            (2000, 128, 1),
        ]
    ):
        yield trial(f"budget{j}", 0, 0.25, 0.25, 4, 5000, 0, 200, us, kib, mix)
    yield "SYNC"
    yield trial("endurance", 0, 0.3, -0.3, 4, 116000, 0, 200, 3000, 16)
    yield "SYNC"
    yield "OFF"
    for n in range(3):
        yield f"angle0r{n}_480 MAP .48 0"


def internal():
    yield "RES"
    yield "PROFILE"
    for j, setting in enumerate(arms):
        yield config(*setting)
        yield trial("speed" + str(j), 4, 0.5, -0.5, 1, 4500, 45)
        yield trial("pulse" + str(j), 6, 1, -1, 1, 5400, 54)
        yield trial("flip" + str(j), 5, 0.6, -0.6, 1, 3000, 32)
    yield "sweep2 CURRENT Q"
    yield "step2 STEP"
    yield config(0)
    yield "probe CURRENT Q"
    yield from placement()
    yield trial("hot", 0, 2.8, -2.8, 1, 2000, 20)
    yield config(*final)
    for j, (us, kib, mix) in enumerate(
        [
            (1000, 16, 0),
            (2000, 16, 0),
            (3500, 16, 0),
            (4000, 16, 0),
            (2000, 64, 1),
            (3000, 128, 0),
            (2000, 128, 1),
        ]
    ):
        yield trial(f"budget{j}", 0, 0.25, 0.25, 4, 5000, 0, 200, us, kib, mix)
    yield "SYNC"
    yield trial("endurance", 0, 0.30, -0.30, 4, 120000, 0, 200, 3000, 16)
    yield "SYNC"
    yield "OFF"
    for i in range(3):
        yield f"angle0r{i}_480 MAP .48 0"
