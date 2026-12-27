import sys

import numpy as np
from board_check import board

from world import lib, out

dtype = np.dtype(
    board.descr
    + [(k, "<f4") for k in "al ar pl pr ul ur h0 h1".split()]
    + [("net", "<u4")]
)


def read(name):
    return np.fromfile(out / name / "live/data.bin", dtype).view(np.recarray)


def test(name):
    dest = out / name
    events = (
        (dest / "live/events.log").read_bytes().decode(errors="ignore").splitlines()
    )
    for slot in [1, 2]:
        rows = np.array(
            [r.split()[-6:] for r in events if f" TEST {slot} " in r], float
        )
        if not len(rows):
            continue
        x = np.load(dest / "frozen.npy")
        p = np.load(dest / f"slot{slot}.npy")
        h, w, m, _ = np.load(dest / "specs.npy")[slot]
        state = np.zeros(128, "f")
        z = np.zeros(2, "f")
        result = []
        for i in range(1024):
            if i == 768:
                state.fill(0)
            lib.infer(
                p.ctypes.data,
                h,
                w,
                m,
                x[i % 128].ctypes.data,
                state.ctypes.data,
                z.ctypes.data,
            )
            result.append([4 * np.tanh(z[0] - z[1]), 4 * np.tanh(z.sum()), *state[:2]])
        err = abs(rows[:, 1:5] - np.array(result)[rows[:, 0].astype(int)])
        print(
            name,
            slot,
            len(rows),
            err.max(0),
            np.percentile(rows[:, -1], [50, 95, 99, 100]),
        )


if __name__ == "__main__":
    for name in sys.argv[1:]:
        test(name)
        a = read(name)
        print("frames", len(a))
        if len(a):
            print(
                "gaps",
                np.sum(np.diff(a.seq) - 1),
                "last",
                a[-1][
                    ["mode", "net", "pitch", "v", "roll", "owner", "x", "yaw", "volt"]
                ],
            )
            for owner in (0, 2):
                b = a[(a.owner == owner) & (a.infer > 0)]
                if len(b):
                    print(
                        owner,
                        len(b),
                        np.percentile(b.infer, [50, 95, 99, 100]),
                        np.percentile(b.total, [50, 95, 99, 100]),
                    )
