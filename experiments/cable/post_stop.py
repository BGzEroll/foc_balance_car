"""用已发生的运动和真实停稳状态筛选负载阶跃，不把未运动算恢复。"""

from multiprocessing import Pool

from objects import domain, floor_family

from engine import model, np, out, run, status
from metrics import braking, write


def trial(job):
    name, j, kind = job
    r = np.random.default_rng(704191 + j // 2)
    c = floor_family(domain(r, 1, j % 6 >= 4), r)
    u = np.zeros((2480, 17), "f")
    sign = (-1) ** j
    u[140:360, 0] = 0.15 * sign
    u[:, 12:14] = [0.045, 0.024]
    # 归零 3 秒后加载，保留无附加外力的配对轨迹。
    if kind == "pulse":
        u[960:984, 6] = -0.16 * sign
    if kind == "push":
        u[960:990, 6] = -0.85 * sign
    if kind == "tight":
        u[960:1520, 6] = -0.08 * sign
        u[1880:, 6] = -0.08 * sign
    p, cfg = model(name)
    y = run(p, c, u, cfg)[0]
    row = dict(model=name, j=j, kind=kind, status=status(y, len(u)))
    if len(y) == len(u):

        def segment(i, n):
            a = y[i : i + n]
            return braking(
                a[:, 17],
                a[:, 18],
                a[:, 20],
                a[:, 4],
                a[:, 11:13].mean(1),
                a[:, 13:15].mean(1),
                sign,
            )

        previous = segment(360, 600)
        movement = np.ptp(y[140:420, 17])
        ready = (
            movement > 0.005
            and np.isfinite(previous["strict"])
            and not previous["restart"]
            and previous["tail"] < 0.009
        )
        i = 1520 if kind == "tight" else (990 if kind == "push" else 984)
        after = segment(i, 350 if kind == "tight" else 1200)
        row.update(
            motion=movement,
            ready=int(ready),
            initial=np.ptp(y[960 : i + 120, 17]),
            displacement=max(abs(y[960:1520, 17] - y[960, 17])),
            return_time=after["strict"],
            restart=after["restart"],
            travel=after["travel"],
            tail=after["tail"],
            residual=y[i + 349, 17] - y[960, 17],
            unload=max(abs(y[1520:1880, 17] - y[1520, 17])),
            retight=max(abs(y[1880:, 17] - y[1880, 17])),
            final=segment(1880, 600)["strict"],
        )
    return row


if __name__ == "__main__":
    with Pool(4) as pool:
        write(
            out / "post.csv",
            pool.map(
                trial,
                [
                    (name, j, k)
                    for name in ["holdbrake.npy", "catch/g008.npy", "control/g008.npy"]
                    for j in range(20)
                    for k in ("free", "pulse", "push", "tight")
                ],
            ),
        )
