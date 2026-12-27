"""静止反事实对照。相同对象、命令前史和噪声分别有无激励，保留漂移与无响应。"""

import sys

import numpy as np

from bench import classify, distribution, params, wr
from return_test import fields, recovery, rms
from world import out, run


def evaluate(name):
    args = params(name)
    rows = []
    start = 1200
    for j in range(12):
        c = distribution(220050 + j, j >= 8)
        rng = np.random.default_rng(20461 + j)
        u = np.zeros((2400, 7), "f")

        def play(a):
            return run(args[0], c, a, *args[1:])[0]

        ref = play(u)
        sign = (-1) ** j
        for key, n, drive in [
            ("push", rng.integers(13, 30), [0, 0, 0, 0, rng.uniform(0.4, 1.3)]),
            ("bias", 340, [0, 0, 0, 0, rng.uniform(0.06, 0.24)]),
            ("single", 19, [0, 0, 0.24, 0, 0]),
            ("common", 18, [0, 0, 0.32, 0.32, 0]),
            ("diff", 14, [0, 0, 0.17, -0.17, 0]),
            ("drive", 260, [0.065, 0, 0, 0, 0]),
            ("turn", 110, [0, 0.32, 0, 0, 0]),
        ]:
            cmd = u.copy()
            end = start + n
            cmd[start:end, [0, 1, 4, 5, 6]] = np.array(drive) * sign
            y = play(cmd)

            def measure(a):
                return recovery(
                    (start, end),
                    a[:, 37],
                    a[:, 38],
                    a[:, 18],
                    a[:, 4],
                    a[:, 19],
                    a[:, 20],
                    a[:, 13:15],
                    a[:, 17],
                    a[:, 27],
                    key in ("diff", "turn"),
                )

            row = dict(
                policy=name,
                case=key,
                j=j,
                status=classify(y, len(cmd)),
                quiet=0,
                control=0,
                difference=np.nan,
                confirmed=0,
                **dict.fromkeys(fields, np.nan),
            )
            if len(y) == len(ref) == len(cmd):
                assert np.array_equal(ref[:start], y[:start])
                before = y[start - 100 : start]
                quiet = (
                    rms(before[:, 18]) < 0.009
                    and rms(before[:, 20]) < 0.045
                    and rms(before[:, 4]) < 0.09
                )
                base = measure(ref)
                trial = measure(y)
                yaw = key in ("diff", "turn")
                col = 27 if yaw else 17
                d = np.max(abs(y[start : end + 100, col] - ref[start : end + 100, col]))
                row.update(
                    quiet=int(quiet),
                    control=base[0],
                    difference=d,
                    confirmed=int(
                        quiet and trial[0] and d > (0.004 if yaw else 0.0005)
                    ),
                    **dict(zip(fields, trial)),
                )
            rows.append(row)
    wr(out / (name + ".paired.csv"), rows)


if __name__ == "__main__":
    evaluate(sys.argv[1])
