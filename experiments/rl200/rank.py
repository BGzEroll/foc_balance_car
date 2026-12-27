import csv
import sys

import numpy as np

from sim import out


def summarize(file):
    with open(file) as f:
        a = list(csv.DictReader(f))

    def mean(k, cases=None):
        return np.mean(
            [float(r[k]) for r in a if r[k] and (cases is None or r["case"] in cases)]
        )

    row = {
        "name": a[0]["name"],
        "n": len(a),
        "alive": sum(int(x["alive"]) for x in a),
        "passed": sum(int(x["passed"]) for x in a),
    }
    for k in (
        "pitch_rms",
        "v_rmse",
        "yaw_rmse",
        "drift",
        "brake_m",
        "brake_s",
        "iq2",
        "sat",
        "jitter",
    ):
        row[k] = round(mean(k), 6)
    for name, k, tasks in [
        ("forward", "v_gain", ["step", "low", "blend"]),
        ("yaw", "yaw_gain", ["yaw", "blend"]),
        ("reverse", "v_gain", ["reverse"]),
        ("support", "recover", ["ride_p", "ride_n", "support_p", "support_n"]),
    ]:
        row[name] = round(mean(k, tasks), 5)
    return row


if __name__ == "__main__":
    for f in sorted(out.glob(sys.argv[1] + "_*.csv")):
        r = summarize(f)
        print(
            r["name"],
            r["alive"],
            r["passed"],
            *[
                r[k]
                for k in (
                    "forward",
                    "yaw",
                    "reverse",
                    "pitch_rms",
                    "iq2",
                    "jitter",
                    "drift",
                    "support",
                )
            ],
        )
