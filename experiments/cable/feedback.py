"""把 A 的短脉冲和方向性失败转换为仿真回归。在训练前以回报选择命令投影。"""

from multiprocessing import Pool

from objects import domain, floor_family

from engine import model, np, out, run, status
from metrics import write


def evaluate(arg):
    p, cfg, j = arg
    rng = np.random.default_rng(752019 + j)
    c = floor_family(domain(rng, 1), rng)
    c[6] = [4, 5, 6][j % 3]
    c[5] = 0.85
    c[22] = 0
    v, n = [(0.15, 220), (0.10, 120), (0.095, 118), (0.32, 295), (0.60, 375)][j % 5]
    v *= (-1) ** j
    u = np.zeros((n + 870, 17), "f")
    u[90 : 90 + n, 0] = v
    if j % 5 == 2:
        u[114:190, 1] = 0.38 * np.sign(v)
    if j % 4 != 0:
        u[:692, 6] = [0, 0.08, -0.08, 0.055][j % 4]
        u[:, 12] = rng.uniform(0.025, 0.058)
    y = run(p, c, u, cfg)[0]
    if status(y, len(u)) != "time":
        return [len(y), 200, 0, 0, 0, 0]
    i = 90 + n
    gain = y[90:i, 18].mean() / v
    v0 = y[i, 18] / v
    dx = y[i:, 17] - y[i, 17]
    s = 0.02 + 0.19 * abs(v)
    rebound = np.sum(abs(y[i + 86 :, 18])) * 0.005
    loss = (
        11 * abs(gain - (0.90 if n > 200 else 0.52))
        + 8 * abs(v0 - 1.11)
        + 1.3 * max(abs(dx)) / s
        + 2.8 * rebound / s
        + 1.5 * np.log1p(np.ptp(dx[140:]) / 0.01)
        + 0.7 * abs(y[i, 11:13].mean() - y[i - 1, 11:13].mean())
    )
    return [len(y), loss, gain, v0, max(abs(dx)), rebound]


if __name__ == "__main__":
    with Pool(12) as pool:
        rows = []
        for name, src in [
            ("driveB", "adjust/g005.npy"),
            ("driveC", "adjustC/g005.npy"),
        ]:
            base, cfg = model(src)
            d = out / name
            d.mkdir(exist_ok=True)
            cfg.save(d)
            best = 1e8
            for i, inc in enumerate([-0.04, 0, 0.04, 0.08, 0.12, 0.16, 0.2]):
                for frac in [0, 0.25, 0.55]:
                    p = base.copy()
                    w = base[9] + base[11] - inc
                    p[9] = (1 - frac) * w
                    p[11] = w * frac
                    a = np.array(pool.map(evaluate, [(p, cfg, j) for j in range(20)]))
                    score = a[:, 1].mean() + 0.07 * max(a[:, 1])
                    rows.append(
                        dict(
                            job=name,
                            inc=inc,
                            fraction=frac,
                            score=score,
                            steps=a[:, 0].sum(),
                            gain=np.mean(a[:, 2]),
                            ratio=np.mean(a[:, 3]),
                            distance=np.mean(a[:, 4]),
                            rebound=np.mean(a[:, 5]),
                        )
                    )
                    if score < best:
                        best = score
                        np.save(d / "start.npy", p)
            print(
                min([r for r in rows if r["job"] == name], key=lambda r: r["score"]),
                flush=True,
            )
        write(out / "feedback.csv", rows)
