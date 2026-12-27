from pathlib import Path

import numpy as np

fields = (
    ["seq", "us", "dt", "mode", "key"]
    + ["pitch", "rate", "yaw", "yr", "x", "v", "wl", "wr", "volt", "forward", "turn"]
    + [s + k for s in "lr" for k in ["us", "req", "dist", "comp", "ref", "iq"]]
)
dtype = np.dtype(
    [(k, "<u4" if i < 5 or k.endswith("us") else "<f4") for i, k in enumerate(fields)]
)


def read(folder):
    if Path(folder).suffix == ".npz":
        return np.load(folder)["a"].view(np.recarray)
    a = np.fromfile(Path(folder) / "data.bin", dtype=dtype).view(np.recarray)
    return a


if __name__ == "__main__":
    import sys

    a = read(sys.argv[1])
    print(len(a), len(a) and (a[-1], np.sum(np.diff(a.seq) != 1)))
