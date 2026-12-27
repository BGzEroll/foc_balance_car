import csv
import sys

from assess import model
from world import alive, domain, np, out, run


def gate(name):
    f = out / name
    p = np.load(f / "best.npy" if f.is_dir() else f)
    rows = []
    for j in range(36):
        r = np.random.default_rng(60210 + j)
        c = domain(r, 1)
        c[0] = 1.071 if j % 2 else -0.961
        c[2] = r.uniform(0.6, 0.78)
        c[11] = r.uniform(8.0, 8.22)
        c[7] *= 0.5
        c[21] = r.uniform(-0.025, 0.009)
        u = np.zeros((1300, 2), "f")
        y = run(p, c, u, *model(name))[0]
        ok = alive(y, len(u))
        rows.append(
            [
                j,
                c[0],
                ok,
                np.argmax(y[:, 22]) * 0.005 if y[:, 22].any() else -1,
                np.ptp(y[:, 17]),
                max(abs(y[:, 18])),
                np.ptp(y[-300:, 17]),
                np.std(y[-300:, 20]),
                abs(y[:, 13:15]).max(),
                np.std(y[-300:, 8]),
                np.std(y[-300:, 4]),
            ]
        )
    with open(out / (name.replace("/", "_") + ".gate"), "w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            "j pitch ok capture span vmax last_span yaw peak v_sd rate_sd".split()
        )
        w.writerows(rows)
    a = np.array(rows)
    print(
        name,
        int(a[:, 2].sum()),
        np.round(np.mean(a[:, 3:], axis=0), 4),
        np.max(a[:, 4]),
        flush=True,
    )


if __name__ == "__main__":
    for name in sys.argv[1:]:
        gate(name)
