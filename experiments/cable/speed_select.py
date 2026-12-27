"""对长推与短推训练点做参数插值。改变相邻指令列投影分配，稳态两列合计不变。"""

from multiprocessing import Pool

from engine import model, np, out
from metrics import write
from speed_lead import screen


def point(args):
    i, t, b = args
    p, cfg = model("slope/g000.npy")
    p += t * (model("fine/best.npy")[0] - p)
    p[9] += b
    p[11] -= b
    d = out / "blend"
    name = f"b{i:03}.npy"
    np.save(d / name, p)
    scores = screen(p, cfg)
    del scores["v0"]
    return {"name": name, "t": t, "b": b, **scores}


if __name__ == "__main__":
    d = out / "blend"
    d.mkdir(exist_ok=True)
    model("slope/g000.npy")[1].save(d)
    with Pool(8) as pool:
        scores = pool.map(
            point,
            [
                (k * 7 + j, t, b)
                for k, t in enumerate([0, 0.2, 0.4, 0.6, 0.8, 1.0])
                for j, b in enumerate([-0.06, 0, 0.04, 0.08, 0.12, 0.16, 0.20])
            ],
            chunksize=1,
        )
    write(d / "cost.csv", scores)
    for r in scores:
        print(r["name"], *np.round(list(r.values())[1:], 4))
