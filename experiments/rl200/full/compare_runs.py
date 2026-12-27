"""配对比较与误差分布，保留最差种子和未完成任务。"""

from stats import get, np, out, wr


def compare():
    rows = []
    pairs = []
    for ref in ["policy555", "lqi", "scale1end", "scale2end", "cem1", "nom1", "fit0"]:
        baseline = get(out / f"hold_{ref}.csv")
        for name in ["fit2", "fit1", "fp2"] if ref != "nom1" else ["cem1"]:
            trial = get(out / f"hold_{name}.csv")
            for kind in ("core", "long", "switch"):
                z = [
                    (a, b)
                    for i, (a, b) in enumerate(zip(baseline, trial))
                    if (i < 102 if kind == "core" else a["case"] == kind)
                ]
                for field in [
                    "passed",
                    "v_rmse",
                    "yaw_rmse",
                    "iq2",
                    "drift",
                    "pitch_rms",
                    "xmax",
                    "ymax",
                    "duration",
                ]:
                    values = []
                    for a, b in z:
                        assert (a["case"], a["seed"]) == (b["case"], b["seed"])
                        values.append(float(b[field]) - float(a[field]))
                    x = np.array(values)
                    rows.append(
                        [
                            ref,
                            name,
                            kind,
                            field,
                            len(z),
                            x.mean(),
                            x.std(ddof=1),
                            np.median(x),
                            np.quantile(x, 0.95),
                            x.max(),
                            z[x.argmax()][0]["seed"],
                        ]
                    )
            for a, b in zip(baseline, trial):
                if a["case"] not in (
                    "low",
                    "step",
                    "lowneg",
                    "stepneg",
                    "blend",
                    "long",
                    "yaw",
                ):
                    continue
                if not (int(a["passed"]) and int(b["passed"])):
                    continue
                if (
                    max(abs(float(b[k]) - float(a[k])) for k in ["v_gain", "yaw_gain"])
                    > 0.1
                ):
                    continue
                pairs.append([ref, name, a["case"], a["seed"], a["iq2"], b["iq2"]])
    wr(
        "paired",
        "ref candidate suite metric n mean_delta sd_delta median_delta p95_delta max_delta seed_at_max",
        rows,
    )
    wr("effort", "ref candidate case seed ref_iq2 candidate_iq2", pairs)


if __name__ == "__main__":
    compare()
