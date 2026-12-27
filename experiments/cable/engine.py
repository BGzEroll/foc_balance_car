import ctypes as ct
import json
import os
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

out = Path(os.environ["T"])
lib = ct.CDLL(str(out / "cable.so"))
lib.load.argtypes = [ct.c_char_p]
assert lib.load(os.fsencode(out / "fitted.xml"))
ptr = ct.c_void_p
lib.rollout.argtypes = [ptr] * 7
lib.infer.argtypes = [ptr, ct.c_int, ptr, ptr, ptr, ct.c_int, ct.c_int]
lib.infer.restype = None


@dataclass(frozen=True)
class Config:
    dim: int = 16
    reference: int = 1
    clear: int = 0
    mirror: int = 1
    direct: int = 1
    encoding: int = 0

    def save(self, d):
        (d / "actor.json").write_text(json.dumps(asdict(self), indent=2) + "\n")


def model(name):
    p = out / name
    cfg = (
        Config(**json.loads((p.parent / "actor.json").read_text()))
        if name != "holdbrake.npy"
        else Config()
    )
    return np.load(p), cfg


def run(p, c, u, cfg, noise=None):
    n = len(u)
    p = np.ascontiguousarray(p, "f")
    c = np.ascontiguousarray(c, "f")
    assert p.size == 130 * cfg.dim + 3392 and len(c) in (36, 37)
    if len(c) == 36:
        c = np.append(c, np.float32(0))
    a = np.zeros((n, 17), "f")
    a[:, : u.shape[1]] = u
    if noise is not None:
        a[:, 2:4] = noise
    shape = np.array(
        [n, cfg.dim, cfg.reference, cfg.clear, cfg.mirror, cfg.direct, cfg.encoding],
        "i",
    )
    t = np.empty((n, 50), "f")
    x = np.empty((n, cfg.dim), "f")
    h = np.empty((n, 64), "f")
    k = lib.rollout(*[v.ctypes.data for v in [c, a, p, shape, t, x, h]])
    return t[:k], x[:k], h[:k]


def status(t, n):
    if not np.isfinite(t).all() or t[-1, 23]:
        return "numerical"
    if t[-1, 28]:
        return "missed"
    if t[-1, 29] or t[-1, 39] == 3:
        return "tilt"
    if t[-1, 39] == 2:
        return "contact"
    return "time" if len(t) == n else "fall"


def transfer(old, d, seed):
    # 三条输入投影都按同一线性映射展开。未匹配的通道小随机初始化。
    rng = np.random.default_rng(seed)
    w = np.zeros((16, d), "f")
    w[0, 0] = -1
    w[1, 4] = w[2, 8] = w[3, 9] = w[5, 5] = w[6, 10] = 1
    w[8, 6:8] = [-1, 1]
    for i in (9, 11):
        w[i : i + 2, i + 4 : i + 6] = [[0.5, 0.5], [-0.5, 0.5]]
    w[13:15, 17:19] = np.array([[-1, -1], [1, -1]]) * (0.5 / 1.3)
    w[15, 19] = 1
    if d >= 22:
        w[4, 20] = 6 / 22
        w[7, 21] = 1
    mapped = old[:2080].reshape(130, 16) @ w
    missing = ~w.any(axis=0)
    mapped[:, missing] = rng.normal(0, 0.0008, (130, missing.sum()))
    return np.r_[mapped.ravel(), old[2080:]].astype("f")
