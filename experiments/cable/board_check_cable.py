"""板上冻结序列、动作采纳和回中控制状态。"""

import sys

from world import lib as old

from engine import lib, np, out


def check(name):
    d = out / name
    lines = (d / "live/events.log").read_bytes().decode(errors="replace").splitlines()
    for id in [1, 2]:
        actual = {}
        for line in lines:
            a = line.split()
            if len(a) == 10 and a[2:4] == ["TEST", str(id)]:
                try:
                    actual[int(a[4])] = np.array(a[5:9], float)
                except ValueError:
                    pass
        x = np.load(d / ("vectors.npy" if id == 2 else "frozen.npy"))
        p = np.load(d / f"slot{id}.npy")
        h = np.zeros(64, "f")
        z = np.zeros(2, "f")
        errs = []
        for i in range(1024):
            if i == 768:
                h.fill(0)
            if id == 1:
                old.infer(
                    p.ctypes.data,
                    32,
                    32,
                    1,
                    x[i % 128].ctypes.data,
                    h.ctypes.data,
                    z.ctypes.data,
                )
            else:
                lib.infer(
                    p.ctypes.data,
                    x.shape[1],
                    x[i].ctypes.data,
                    h.ctypes.data,
                    z.ctypes.data,
                    1,
                    1,
                )
            if i in actual:
                errs.append(
                    abs(
                        actual[i]
                        - [4 * np.tanh(z[0] - z[1]), 4 * np.tanh(z.sum()), *h[:2]]
                    )
                )
        print(name, id, len(errs), np.max(errs, axis=0))


if __name__ == "__main__":
    check(sys.argv[1])
