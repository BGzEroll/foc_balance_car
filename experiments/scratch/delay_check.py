"""指令撤销后改变模拟 IMU 年龄和执行延迟，保留所有失稳样本。"""

import sys
from multiprocessing import Pool

import numpy as np

from objects import domain, floor_family
from tracks import shapes
from world import alive, out, run


def check(arg):
    name, j = arg
    r = np.random.default_rng(33055 + j)
    p = np.load(out / name)
    rows = []
    for ms in [4, 5, 6, 7]:
        c = floor_family(domain(r, 1), r)
        c[6] = ms
        c[5] = [0.4, 0.9, 1.4][j % 3]
        c[11] = 8.13
        u = np.zeros((790, 7), "f")
        key = ["h", "q", "n", "e"][j % 4]
        act = next(a for k, t, a in shapes() if k == key)
        u[135 : 135 + len(act), :2] = (-1) ** (j // 2) * act
        y = run(
            p,
            c,
            u,
            mode=(
                6 if name.startswith("park") else 5 if name.startswith("stop") else 4
            ),
        )[0]
        z = y[-360:]
        rate = z[:, 4]
        rows.append(
            [
                ms,
                c[5],
                int(alive(y, len(u))),
                np.std(rate),
                np.std(z[:, 13]),
                np.std(z[:, 18]),
                np.argmax(abs(np.fft.rfft(rate - rate.mean()))) * 200 / len(z),
            ]
        )
    return rows


if __name__ == "__main__":
    with Pool(8) as pool:
        for name in sys.argv[1:]:
            a = np.vstack(pool.map(check, [(name, j) for j in range(12)]))
            np.savetxt(
                out / (name.replace("/", "_") + ".delay"),
                a,
                delimiter=",",
                header="age,lag,ok,rate,iq,speed,hz",
            )
            print(
                name,
                int(a[:, 2].sum()),
                np.round(
                    [np.percentile(a[a[:, 0] == i, 3], 90) for i in [4, 5, 6, 7]], 3
                ),
                flush=True,
            )
