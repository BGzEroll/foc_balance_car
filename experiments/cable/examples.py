from engine import model, np, run
from evaluation import paths

data = {}
for case, c, u, end in paths(0, 874470, 1):
    if case in ("unload", "regrip"):
        for i, name in enumerate(["holdbrake.npy", "catch/g008.npy"]):
            p, cfg = model(name)
            data[case + str(i)] = run(p, c, u, cfg)[0]
np.savez_compressed("results/forces.npz", **data)
