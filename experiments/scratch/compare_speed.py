"""离线按末段实速、方向、运动轴配对。每个参考窗口只使用一次。"""

from tables import load, np, save

a = load("motions")
steady = a[(a.n >= 300) & (a.w == 0) & (a.v != 0) & (a.continuous == 1)]
rows = []
for name in ["lqi", "555", "fit2", "fresh1", "fresh2"]:
    pool = list(steady[steady.policy == name])
    for row in steady[steady.policy == "fresh3"]:
        if not pool:
            break
        delta = np.array([abs(row.mean_v - r.mean_v) / abs(row.mean_v) for r in pool])
        i = delta.argmin()
        if delta[i] > 0.2:
            continue
        ref = pool.pop(i)
        rows.append(
            dict(
                other=name,
                seq=row.seq,
                other_batch=ref.batch,
                other_seq=ref.seq,
                speed=row.mean_v,
                ref_speed=ref.mean_v,
                ripple=row.ripple,
                ref_ripple=ref.ripple,
                yaw=row.yaw_ripple,
                ref_yaw=ref.yaw_ripple,
                iq2_per_s=row.iq2 / (row.n * 0.005),
                ref_iq2_per_s=ref.iq2 / (ref.n * 0.005),
            )
        )
save("equal_speed", rows)
