import numpy as np

from metrics import root, save


def analyze():
    rows = []
    events = []
    for f in sorted(root.glob("data/*/hist[0-9]*.npz")):
        z = np.load(f)
        for i in range(2):
            for ch in range(2):
                h = z["hist"][i, ch].astype(float)
                a = np.arange(len(h))
                n = h.sum()
                u = h @ a / n
                sig = np.sqrt(h @ ((a - u) ** 2) / n)
                x = np.cumsum(h)
                vals = np.searchsorted(x, np.array([1, n * 0.001, n * 0.01, n * 0.5, n * 0.99, n * 0.999, n]))
                ev = h[abs(a - (1880 if i else 1892)) >= 50].sum()
                rows.append(
                    {
                        "batch": f.parent.name,
                        "label": f.stem,
                        "ch": i * 2 + ch,
                        "n": n,
                        "mean": u,
                        "sigma": sig,
                        "min": vals[0],
                        "p001": vals[1],
                        "p01": vals[2],
                        "p50": vals[3],
                        "p99": vals[4],
                        "p999": vals[5],
                        "max": vals[6],
                        "pp": vals[6] - vals[0],
                        "events": ev,
                    }
                )
            for row in z["event"][i, : z["total"][i]]:
                events.append(
                    dict(batch=f.parent.name, label=f.stem, wheel=i, **{k: row[k] for k in row.dtype.names})
                )
    save(root / "hist.csv", rows)
    save(root / "hist-events.csv", events)
    return rows


if __name__ == "__main__":
    for x in analyze():
        if x["ch"] == 1:
            print(x["batch"], x["label"], x["n"], round(x["sigma"], 2), x["pp"], x["events"])
