"""对结构化 CEM 的最优策略单独干预位置输入列，复核偏差、低速跟踪与接触起立耦合。"""

import numpy as np

from accept import trial
from bias import assess
from choose import score
from evaluate import actor, test
from rank import summarize
from sim import out

for i in [13, 17, 22, 30, 42]:
    name = f"position{i}"
    folder = out / name
    folder.mkdir(exist_ok=True)
    p = actor("scale731")[0].copy()
    p[:456].reshape(24, 19)[:, 8] *= i / 10
    np.save(folder / "best.npy", p)
    z = assess(name)
    print(name, z[:, 0].round(4), z[:, 1].mean(), z[:, 3].mean(), flush=True)
    test(name, "val", 2)
    trial(name)
    print("score", score(summarize(out / f"val_{name}.csv")), flush=True)
