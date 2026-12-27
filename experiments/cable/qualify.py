import sys
from multiprocessing import Pool

from objects import domain, floor_family

from engine import model, np, out, run, status
from metrics import write


def trial(arg):
    name, j = arg
    p, cfg = model(name)
    r = np.random.default_rng(517401 + j)
    c = floor_family(domain(r, 1), r)
    c[0] = (-0.961 if j % 2 == 0 else 1.071) + r.uniform(-0.015, 0.015)
    c[2] = r.uniform(0.49, 0.8) if j < 40 else r.uniform(0.4, 0.49)
    c[11] = r.uniform(7.95, 8.23)
    c[6] = r.choice([4, 5, 6])
    c[5] = r.uniform(0.4, 1.15)
    u = np.zeros((690, 17), "f")
    u[:, 6] = r.uniform(-0.09, 0.09)
    u[:, 12] = r.uniform(0.02, 0.08)
    y = run(p, c, u, cfg)[0]
    return dict(
        name=name,
        j=j,
        pitch=c[0],
        mu=c[2],
        status=status(y, len(u)),
        time=np.argmax(y[:, 22]) * 0.005,
        peak=max(abs(y[:, 4])),
        span=np.ptp(y[:, 17]),
        tail=np.std(y[-100:, 18]),
        max_current=max(abs(y[:, 11:13]).ravel()),
    )


if __name__ == "__main__":
    with Pool(10) as pool:
        for name in sys.argv[1:]:
            rows = pool.map(trial, [(name, j) for j in range(56)])
            write(out / (name.replace("/", "_") + ".gate"), rows)
            print(
                name,
                [
                    (
                        sum(x["status"] == "time" for x in sub),
                        round(max(x["peak"] for x in sub), 1),
                        round(max(x["span"] for x in sub), 3),
                    )
                    for sub in [rows[:40:2], rows[1:40:2], rows[40::2], rows[41::2]]
                ],
                flush=True,
            )
