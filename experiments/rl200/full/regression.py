"""固定旧保留集，拆分计分真值变化和对象变化。"""

import numpy as np
from real import wr
from stats import agg, get

from evaluate import actor, cases, metrics, scenario
from sim import out, run


def regression():
    rows = []
    for name in ["policy555", "lqi"]:
        for i, case in enumerate(cases):
            for j in range(6):
                seed = 6153130 + i * 100 + j
                c, u = scenario(case, seed)
                r = np.random.default_rng(3324 + seed)
                c = np.r_[c, [r.uniform(0.10, 0.12), r.uniform(3.0, 10.0)]].astype("f")
                if not case.startswith(("ride", "support")):
                    c[7] = r.uniform(-0.035, 0.035)
                old = out / "legacy" / f"blind_{name}_{case}_{j}.npz"
                t = np.load(old)["data"]
                exact = t.copy()
                exact[:, 19] -= c[7] * np.exp(-t[:, 0] / c[16])
                for label, y in [
                    ("legacy", t),
                    ("truth", exact),
                    ("model", run(c, u, *actor(name))),
                ]:
                    m = metrics(y, case, len(u))
                    rows.append(
                        [
                            name,
                            label,
                            seed,
                            case,
                            *[
                                m[k]
                                for k in [
                                    "alive",
                                    "passed",
                                    "pitch_rms",
                                    "v_rmse",
                                    "yaw_rmse",
                                    "iq2",
                                ]
                            ],
                        ]
                    )
    cols = [
        "model",
        "variant",
        "seed",
        "case",
        "alive",
        "pass",
        "pitch_rms",
        "v_rmse",
        "yaw_rmse",
        "iq2",
    ]
    wr(str(out / "regression"), cols, rows)
    agg("regression", get(out / "regression.csv"), cols[:2], cols[4:])


if __name__ == "__main__":
    regression()
