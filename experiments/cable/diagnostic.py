from multiprocessing import Pool

from objects import domain, floor_family

from engine import Config, np, out, run, status
from metrics import braking, write


def evaluate(j):
    rng = np.random.default_rng(286452 + j)
    c = floor_family(domain(rng, 1, j % 3 == 2), rng)
    p = np.load(out / "holdbrake.npy")
    rows = []
    for sign in [-1, 1]:
        for pattern in (
            "free",
            "load",
            "delay",
            "opposite",
            "rope",
            "rope_flip",
            "axle",
            "high",
            "offset",
            "slow",
            "again",
        ):
            for ref in (1, 0, 2, 3, 4):
                u = np.zeros((940, 17), "f")
                u[:, 12] = 0.03652923
                u[120:340, 0] = 0.15 * sign
                if pattern == "slow":
                    u[280:340, 0] = np.linspace(0.15 * sign, 0, 61)[:-1]
                if pattern == "again":
                    u[395:540, 0] = -0.15 * sign
                if pattern in ("load", "delay", "opposite", "axle", "high", "offset"):
                    u[440 if pattern == "delay" else 340 :, 6] = (
                        -0.08 if pattern == "opposite" else 0.08
                    )
                    if pattern == "axle":
                        u[:, 12] = 0
                    if pattern == "high":
                        u[:, 12] = 0.103
                    if pattern == "offset":
                        u[:, 13] = 0.048
                if pattern.startswith("rope"):
                    u[:, 7] = 1 if pattern == "rope" else -1
                    u[:, 9:15] = [0.10, 1, 0, 0.04, 0, 0.08]
                cfg = Config(reference=ref if ref < 4 else 1, clear=int(ref == 4))
                y = run(p, c, u, cfg)[0]
                for n in (320, 600):
                    t = y[340 : 340 + n]
                    row = dict(
                        seed=j,
                        sign=sign,
                        pattern=pattern,
                        ref=ref,
                        n=n,
                        status=status(y, len(u)),
                    )
                    if len(t) == n:
                        row.update(
                            braking(
                                t[:, 17],
                                t[:, 18],
                                t[:, 20],
                                t[:, 4],
                                t[:, 11:13].mean(1),
                                t[:, 13:15].mean(1),
                                sign,
                            ),
                            dist_est=sign * (t[-1, 7] - t[0, 7]),
                            odopeak=max(sign * t[:, 8]),
                            force=max(abs(t[:, 40])),
                            moment=max(abs(t[:, 42])),
                            yaw_torque=max(abs(t[:, 43])),
                        )
                    rows.append(row)
    return rows


if __name__ == "__main__":
    with Pool(10) as pool:
        rows = [r for block in pool.map(evaluate, range(16)) for r in block]
    write(out / "diagnostic.csv", rows)
    for label in (
        "free",
        "load",
        "delay",
        "opposite",
        "rope",
        "axle",
        "high",
        "offset",
        "slow",
    ):
        for ref in [1, 0, 2, 3, 4] if label in ("free", "load") else [1]:
            print(
                label,
                ref,
                *[
                    np.round(
                        np.median(
                            [
                                [a[k] for k in ("back", "net", "peak", "odopeak")]
                                for a in rows
                                if a["sign"] == -1
                                and a["ref"] == ref
                                and a["n"] == n
                                and a["pattern"] == label
                                and "net" in a
                            ],
                            0,
                        ),
                        4,
                    )
                    for n in (320, 600)
                ],
            )
