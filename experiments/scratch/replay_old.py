"""保留旧的 102 条核心和 114 条扩展的任务定义与评分，旧分数不用于新验收。"""

import sys

from evaluate import metrics
from sim import run as legacy
from suite import cases, extra, root_seed, trial

from bench import params, wr
from world import np, out, run


def compare(name):
    args = params(name)
    rows = []
    for i, k in enumerate(cases + extra):
        for j in range(6):
            seed = root_seed + i * 100 + j
            c, u = trial(k, seed, j)
            if name in ("lqi", "555", "fit2", "fp2"):
                y = legacy(c, u, None if name == "lqi" else args[0])
            else:
                c = np.pad(c, (0, 10))
                c[26:30] = [1, 14, 14, -c[10]]
                y = run(args[0], c, u, *args[1:])[0]
            m = metrics(y, k, len(u))
            rows.append(
                dict(
                    name=name,
                    case=k,
                    seed=seed,
                    group="core" if i < 17 else "extra",
                    **m,
                )
            )
    wr(out / f"regression_{name}.csv", rows)
    print(
        name,
        len(rows),
        sum(z["passed"] for z in rows[:102]),
        sum(z["passed"] for z in rows[102:]),
        flush=True,
    )


if __name__ == "__main__":
    compare(sys.argv[1])
