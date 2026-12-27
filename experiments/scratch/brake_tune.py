"""在回报较好的同根检查点附近对位置和指令输入投影做离散搜索。"""

from multiprocessing import Pool

import numpy as np

from return_search import grade, tasks
from world import out


def candidates():
    for gen in ["holdr/g015", "holdfit/g020", "holdfit2/g025", "stopg/g040"]:
        p = np.load(out / (gen + ".npy"))
        for i in range(5):
            for j in range(3):
                q = p.copy()
                q[4] -= 0.02 * i
                q[3] += 0.045 * j
                yield gen, i, j, q


if __name__ == "__main__":
    sets = [tasks(5533, j) for j in range(5)]
    with Pool(12) as pool:
        for i, (gen, a, b, p) in enumerate(candidates()):
            q = pool.map(grade, [(p, d, 6) for d in sets])
            score = np.mean([x[0] for x in q])
            np.save(out / f"parkgrid{i}.npy", p)
            print(i, gen, a, b, round(score, 5), sum(x[1] for x in q), flush=True)
