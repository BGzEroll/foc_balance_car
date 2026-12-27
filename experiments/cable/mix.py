"""保留起立轨迹，在同一实验根上挑选运动和驻停输入投影，随后全参数 PPO。"""

from engine import model, np, out

for kind, dim in [("b", 22), ("c", 26)]:
    base, cfg = model(f"{kind}{dim}/g012.npy")
    for j in [10, 15, 20, 25]:
        q, _ = model(f"r{kind}/g{j:03}.npy")
        for fraction in [0.5, 1.0]:
            name = f"m{kind}{j}_{int(fraction * 10)}"
            d = out / name
            d.mkdir(exist_ok=True)
            cfg.save(d)
            p = base.copy()
            for k in [9, 10, 11, 12, 20, 21] + ([22, 23, 24, 25] if dim == 26 else []):
                idx = slice(k, dim * 130, dim)
                if k >= 22:
                    p[idx] += fraction * 0.18 * (q[idx] - p[idx])
                else:
                    p[idx] += fraction * (q[idx] - p[idx])
            np.save(d / "start.npy", p)
