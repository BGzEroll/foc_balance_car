"""独立验证带延迟的一阶电流、偏航评分及接管观测。"""

import ctypes as ct

import numpy as np

from fields import response_gain
from sim import calibrated, lib, ptr, run

v = np.zeros((100, 33))
v[:, 2] = np.tile([0.55, -0.8], 50)
for gain in [1, -1, 0]:
    v[:, 20] = gain * v[:, 2]
    for pitch in [0, 0.6]:
        v[:, 19] = pitch * v[:, 2]
        assert abs(response_gain(v, 1) - gain) < 1e-7
lib.circuit.argtypes = [ptr, ct.c_int, ct.c_float, ptr]
for lag in [0, 0.24, 0.99, 1, 1.01, 2.75, 7.62]:
    y = np.repeat([0, 0.3, 0.3, -0.4, 0, 0.1, 0.2, -0.5, 0], 5).astype("f")
    obs = np.empty((len(y), 2), "f")
    lib.circuit(y.ctypes.data, len(y), lag, obs.ctypes.data)
    # 独立阶跃叠加，第二列取任意相邻毫秒的解析积分差。
    t = np.maximum(0, np.arange(len(y) + 1)[:, None] - np.arange(len(y)) - lag)
    step = 1 - np.exp(-t / 0.31831)
    delta = np.diff(y, prepend=0)
    expected = np.column_stack(
        [(step @ delta)[1:], np.diff((t - 0.31831 * step) @ delta)]
    )
    print(lag, abs(expected - obs).max(axis=0))
    assert np.allclose(obs, expected, atol=1e-6)
c = calibrated()
c[0] = 0
c[7] = 0.03
u = np.zeros((50, 2), "f")
t = run(c, u, u, flags=4)
assert abs(t[0, 3] - 0.03) < 1e-6 and not t[0, 19]
assert np.array_equal(t, run(c, u, u, flags=4))
