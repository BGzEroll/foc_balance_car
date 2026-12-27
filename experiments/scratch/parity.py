from world import np, out, run

a = np.load(out / "parity/check.npz")
p = np.load(out / "eg1/best.npy")
for i, c in enumerate(a["specs"]):
    y, x, h = run(p, c, a["u"])
    b = a["y"][:, i]
    for n in (40, 250, len(y)):
        n = min(n, len(y))
        print(
            i,
            n,
            "max_v,p,iq,d,action,x,h",
            *[f"{abs(y[:n, k] - b[:n, k]).max():.5g}" for k in (18, 19, 13, 15, 11)],
            float(abs(x[:n] - a["x"][:n, i]).max()),
            float(abs(h[:n] - a["h"][:n, i]).max()),
            "rms",
            np.mean(y[:n, 18] ** 2) ** 0.5,
            np.mean(b[:n, 18] ** 2) ** 0.5,
        )
