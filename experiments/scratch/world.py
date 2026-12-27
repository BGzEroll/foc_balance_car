import ctypes as ct
import os
from pathlib import Path

import numpy as np

out = Path(os.environ["T"])
lib = ct.CDLL(str(out / "arena.so"))
lib.load.argtypes = [ct.c_char_p]
assert lib.load(os.fsencode(out / "fitted.xml"))
ptr = ct.c_void_p
lib.rollout.argtypes = [ptr] * 7
lib.infer.argtypes = [ptr, ct.c_int, ct.c_int, ct.c_int, ptr, ptr, ptr]
lib.infer.restype = None

from objects import domain as domain
from objects import nominal as nominal


def run(p, c, u, h=32, w=32, mirror=True, mode=0, clear=False, baseline=0):
    a = np.zeros((len(u), 7), "f")
    a[:, : u.shape[1]] = u
    shape = np.array([len(a), h, w, int(mirror), mode, int(clear), baseline], "i")
    t = np.empty((len(a), 45), "f")
    x = np.empty((len(a), 16), "f")
    hidden = np.empty((len(a), h * 2), "f")
    c = np.ascontiguousarray(c, "f")
    p = np.ascontiguousarray(p, "f")
    assert len(c) == 36 and (
        baseline
        or len(p)
        == 32 + 16 * w + (3 * h * (16 + h + 2) if h else w * w) + 2 * (w + (h or w))
    )
    n = lib.rollout(*[z.ctypes.data for z in (c, a, p, shape, t, x, hidden)])
    return t[:n], x[:n], hidden[:n]


def alive(y, n):
    return len(y) == n and not y[-1, [23, 28, 29, 39]].any() and np.isfinite(y).all()
