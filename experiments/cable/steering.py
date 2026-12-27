"""在未见偏航附加载荷下，用环境回报扫描偏航命令与测量投影。"""

from multiprocessing import Pool

from objects import domain, floor_family

from engine import model, np, out, run, status
from metrics import write


def score(a):
    p, cfg, i, j, k = a
    r = np.random.default_rng(7553 + k)
    c = floor_family(domain(r, 1), r)
    c[6] = r.choice([4, 5, 6])
    u = np.zeros((806, 17), "f")
    u[80:446, 1] = [0.38, 0.8, 1.35, 2.094][k % 4] * (-1) ** (k // 2)
    u[120:376, 0] = [0, 0.13, 0.51, -0.26][k // 4]
    u[180:490, 6] = (-1) ** k * 0.084
    u[:, 13] = 0.035
    p = p.copy()
    p[32] += i
    p[27] += j
    y = run(p, c, u, cfg)[0]
    if status(y, len(u)) != "time":
        return 120, len(y)
    return (
        3 * np.mean(abs(y[80:446, 20] - u[80:446, 1]))
        + np.mean(abs(y[446:, 20]))
        + np.mean(abs(y[:, 18] - u[:, 0]))
        + np.std(y[-130:, 4])
    ), len(y)


if __name__ == "__main__":
    p, cfg = model("catch/g008.npy")
    dest = out / "steer"
    dest.mkdir(exist_ok=True)
    cfg.save(dest)
    rows = []
    with Pool(10) as pool:
        for i in [-0.15, -0.07, 0, 0.06, 0.12, 0.2]:
            for j in [-0.17, -0.08, 0, 0.09]:
                scores = pool.map(score, [(p, cfg, i, j, k) for k in range(16)])
                rows.append(
                    dict(
                        i=i,
                        j=j,
                        score=np.mean([a[0] for a in scores]),
                        steps=sum(a[1] for a in scores),
                    )
                )
    best = min(rows, key=lambda a: a["score"])
    p[32] += best["i"]
    p[27] += best["j"]
    np.save(dest / "start.npy", p)
    write(out / "steer.csv", rows)
    print(best, flush=True)
