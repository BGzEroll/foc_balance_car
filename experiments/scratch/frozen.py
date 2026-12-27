"""不读取仿真真值，逐段比较板上冻结输入的 PyTorch、C++ 和 UART 输出。"""

import numpy as np
import torch

from learner import Actor
from world import lib, out

torch.set_num_threads(1)
for name in ["fresh1", "fresh2", "fresh3"]:
    dest = out / name
    lines = (dest / "live/events.log").read_text(errors="replace").splitlines()
    x = np.tile(np.load(dest / "frozen.npy"), (8, 1))
    for slot in (1, 2):
        rows = np.array([a.split()[-6:] for a in lines if f" TEST {slot} " in a], float)
        assert np.array_equal(rows[:, 0], np.arange(1024))
        h, w, m, mode = np.load(dest / "specs.npy")[slot]
        p = np.load(dest / f"slot{slot}.npy")
        net = Actor(int(h), int(w), int(m))
        net.load(p)
        a = np.zeros(128, "f")
        z = np.zeros(2, "f")
        b = torch.zeros(1, h * 2)
        py = []
        cpp = []
        with torch.no_grad():
            for j, v in enumerate(x):
                if j == 768:
                    a.fill(0)
                    b.zero_()
                lib.infer(
                    p.ctypes.data, h, w, m, v.ctypes.data, a.ctypes.data, z.ctypes.data
                )
                obs = torch.from_numpy(v).view(1, 1, 16)
                u = net(obs, b)[0, 0]
                if h:
                    b = net.core(torch.cat((obs, obs * net.flip)), b.view(1, 2, h))[
                        1
                    ].reshape(1, 2 * h)
                py.append(
                    [
                        4 * torch.tanh(u[0] - u[1]),
                        4 * torch.tanh(u.sum()),
                        *(b[0, :2].tolist() if h else [0.0, 0.0]),
                    ]
                )
                cpp.append([4 * np.tanh(z[0] - z[1]), 4 * np.tanh(z.sum()), *a[:2]])
        for key, ref in [("torch", py), ("cpp", cpp)]:
            print(name, slot, key, *abs(rows[:, 1:5] - np.array(ref)).max(0))
