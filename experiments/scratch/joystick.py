"""摇杆行程、弹簧回中和保持。训练与独立评估共用量程，采样端不预读。"""

import numpy as np

limits = np.array([0.60, 2 * np.pi / 3])
styles = (
    "cruise",
    "tap",
    "curve",
    "spin",
    "slalom",
    "reverse",
    "double",
    "feather",
    "square",
    "release_turn",
    "cross",
    "roll",
    "trim",
    "lean",
    "quiet",
    "corner",
)


def playback(raw, rng):
    # Xbox 两根轴均按负向原码解码，先经过 3% 原死区再放大。
    edges = np.cumsum(rng.integers(1, 5, len(raw)))
    k = np.arange(len(raw))
    idx = np.maximum.accumulate(np.where(np.isin(k, edges), k, 0))
    code = np.clip(np.rint(32768 - raw[idx] * 32768), 0, 65535)
    u = (32768 - code) / 32768
    return (np.sign(u) * np.maximum(abs(u) - 0.03, 0) / 0.97 * limits).astype("f")


def gesture(rng, style, n, rise=False):
    start = 255 if rise else int(rng.integers(48, 108))
    end = n - int(rng.integers(180, 290))
    v, w = rng.uniform(0.23, 1, 2) * rng.choice([-1, 1], 2)
    if style in ("cruise", "reverse", "corner") and rng.random() < 0.45:
        v = np.sign(v)
    if style in ("feather", "trim"):
        v = rng.uniform(0.046, 0.24) * np.sign(v)
    a = np.zeros((n, 7), "f")
    raw = np.zeros((n, 2))
    i = start

    def go(x, y, hold, ramp=None):
        nonlocal i
        if i >= end:
            return
        m = int(rng.integers(4, 36) if ramp is None else ramp)
        j = min(i + m, end)
        raw[i:j] = np.linspace(raw[i - 1], [x, y], j - i + 1)[1:]
        i = min(j + int(hold), end)
        raw[j:i] = [x, y]

    if style in ("tap", "double"):
        go(v, 0, rng.integers(23, 87))
        if style == "double":
            go(0, 0, rng.integers(20, 76), 8)
            go(v * rng.choice([-1, 1]), w, 70)
    elif style == "curve":
        go(v, 0, 50)
        go(v, w, 95)
        go(v, 0, 65)
        go(v, -w, 132)
    elif style == "spin":
        go(0, w, 100)
        go(0, -w, 126)
    elif style == "release_turn":
        go(v, w, 140)
        go(0, w, 145, 10)
    elif style == "reverse":
        go(v, 0, 136)
        go(-v, 0, 165, rng.integers(6, 30))
    elif style == "square":
        half = int(rng.choice([30, 50, 75]))
        for k in range(8):
            go(v * (-1) ** k * 0.58, 0, half - 6, 6)
    elif style in ("slalom", "cross"):
        for k in range(6):
            go(
                v if style == "slalom" or k % 3 else -v,
                w * (-1) ** k,
                rng.integers(30, 83),
            )
    elif style in ("roll", "trim"):
        for k in range(8):
            go(
                v * rng.uniform(-1, 1),
                w * rng.uniform(-1, 1),
                rng.integers(6, 45),
                rng.integers(18, 78),
            )
    elif style == "quiet":
        a[start : start + 18, 4:6] = rng.choice([-0.3, 0.3])
    else:
        go(
            v,
            w if style == "corner" else 0,
            rng.integers(145, max(146, end - start)),
            rng.integers(55, 135) if style == "lean" else None,
        )
    j = min(n, i + int(rng.integers(4, 24)))
    raw[i:j] = np.linspace(raw[i - 1], [0, 0], j - i + 1)[1:]
    a[:, :2] = playback(raw, rng)
    return a


if __name__ == "__main__":
    r = np.random.default_rng(421)
    a = np.stack([gesture(r, s, 896) for _ in range(24) for s in styles])
    assert np.all(abs(a[:, :, :2]) <= limits + 1e-6) and not np.any(a[:, -140:, :2])
    print(a.shape, abs(a[:, :, :2]).max((0, 1)))
