import numpy as np

from metrics import root, save


def calc(f):
    with np.load(f) as z:
        a = z["path"]
    assert np.all(np.diff(a["seq"]) == 1) and np.all(a["issued"])
    for key, side in [("left", "l"), ("right", "r")]:
        assert np.allclose(a[key], a[side + "actual"])
    d = {k: a[k].astype("i8") for k in a.dtype.names if a.dtype[k].kind == "u"}
    d["divergence"] = abs(d["ladopt"] - d["radopt"])
    cols = {
        "imu_age": ("imu", "read"),
        "state_age": ("state", "read"),
        "estimator": ("est", "state"),
        "wake": ("imu", "est"),
        "body": ("begin", "end"),
        "compute_to_cmd": ("read", "issued"),
        "pair": (None, "divergence"),
    }
    for i in "lr":
        cols.update(
            {
                i + "_" + k: v
                for k, v in {
                    "enc_age": ("e" + i, "read"),
                    "adopt": ("issued", i + "adopt"),
                    "math": ("issued", i + "foc"),
                    "write": ("issued", i + "write"),
                    "latch": ("issued", i + "latch"),
                    "first": ("issued", i + "t10"),
                    "reach": ("issued", i + "t90"),
                    "rise": (i + "t10", i + "t90"),
                    "loop": ("imu", i + "t90"),
                    "state_loop": ("state", i + "t90"),
                }.items()
            }
        )
    for k, (s, e) in cols.items():
        if k[2:] in ("first", "reach", "rise", "loop", "state_loop") and not np.any(
            a["left" if k[0] == "l" else "right"]
        ):
            continue
        ok = (d[e] != 0) if s else np.ones(len(a), dtype=bool)
        if s:
            ok &= d[s] != 0
        values = d[e][ok] - (d[s][ok] if s else 0)
        if len(values):
            yield dict(
                batch=f.parent.name,
                test=f.stem,
                n=len(values),
                miss=len(a) - len(values),
                item=k,
                **dict(
                    zip(
                        ("min", "p50", "p95", "p99", "p999", "max"),
                        np.percentile(values, [0, 50, 95, 99, 99.9, 100]),
                    )
                ),
            )


if __name__ == "__main__":
    rows = []
    for f in sorted(root.glob("data/*/*.npz")):
        with np.load(f) as z:
            if "path" not in z:
                continue
        rows.extend(calc(f))
    save(root / "latency.csv", rows)
