"""S3 主 PWM 80 MHz，中心对齐一周期 8000 tick。所有裕量为计数。"""

from pathlib import Path

import numpy as np

root = Path(__file__).parent


def duties(mag, theta):
    # 以 Vbus 为单位。保留原固件的四舍五入、上下界和共同平移顺序。
    a = mag * np.cos(theta)
    b = mag * np.sin(theta)
    u = np.array([a, -0.5 * a + 0.8660254 * b, -0.5 * a - 0.8660254 * b])
    d = np.clip(np.floor(2000.5 + 4000 * (u - 0.5 * (u.max(0) + u.min(0)))), 320, 3680).astype(int)
    shift = np.minimum(d.min(0) - 320, np.maximum(0, d[:2].max(0) - 1440))
    return d - shift


def plan(d, c=280, fixed=False):
    a, b = d[:2]
    if not fixed:
        a, b = np.maximum(a, b), np.minimum(a, b)
    lower = np.maximum(a, b - c) + 160
    upper = np.minimum(7840 - a - c, 7840 - b - 2 * c) - 160
    old = np.where(lower <= upper, lower, (upper + lower) // 2)
    old = np.where((old < 1600) & (upper >= 1600), 1600, old)
    return old, upper - lower, a, b


def bounds(a, b, c1, c2):
    return np.maximum(a, b - c1) + 160, np.minimum(7840 - a - c1, 7840 - b - c2)


def worst_arc(bad):
    if bad.all():
        return 360.0
    t = np.r_[False, bad, bad, False]
    i = np.where(t[1:] != t[:-1])[0]
    return 360.0 * max(i[1::2] - i[::2], default=0) / len(bad)


def margins(a, b, start, c1, c2):
    return np.minimum(start - a - 160, 7840 - a - start - c1), np.minimum(
        start + c1 - b - 160, 7840 - b - start - c2
    )


def scan():
    theta = np.arange(36000) * np.pi / 18000
    rows = []
    for m in np.arange(0, 481):
        d = duties(m / 1000, theta)
        trigger, gap, a, b = plan(d)
        for k, (c1, c2, lag) in enumerate([(260, 520, 176), (264, 528, 232), (272, 544, 320)]):
            lo, hi = bounds(a, b, c1, c2)
            lo2, hi2 = bounds(b, a, c1, c2)
            # 首版补偿对比
            # 若名义窗口的右端受限，补偿 ISR 到读相位的耗时，保留两端余量。
            advanced = np.minimum(trigger, 3694)
            # 最终版 3540 先触发，实际进入低侧前不能启动。用硬件扫描中最差角附近
            # 典型额外读回开销 40 tick，也独立保留 0 至 80 tick 的边界。
            act = np.minimum(trigger, 3540) + lag
            first = np.where(trigger >= 3540, np.maximum(act, a + 160) + 40, act)
            a3, b3 = margins(a, b, first, c1, c2)
            a4, b4 = margins(a, b, np.where(trigger >= 3540, np.maximum(act, a + 160) + 80, act), c1, c2)
            a1, b1 = margins(a, b, trigger + lag, c1, c2)
            a2, b2 = margins(a, b, advanced + lag, c1, c2)
            both = (hi < lo) & (hi2 < lo2)
            old = (a1 < 0) | (b1 < 0)
            new = (a2 < 0) | (b2 < 0)
            rows.append(
                [
                    m,
                    k,
                    gap.min(),
                    (gap < 0).mean(),
                    (hi - lo).min(),
                    both.mean(),
                    worst_arc(both),
                    a1.min(),
                    b1.min(),
                    old.mean(),
                    worst_arc(old),
                    a2.min(),
                    b2.min(),
                    new.mean(),
                    worst_arc(new),
                    a3.min(),
                    b3.min(),
                    np.mean((a3 < 0) | (b3 < 0)),
                    worst_arc((a3 < 0) | (b3 < 0)),
                    np.minimum(a4, b4).min(),
                ]
            )
    return np.array(rows)


if __name__ == "__main__":
    r = scan()
    np.savetxt(
        root / "window.csv",
        r,
        fmt="%.8g",
        delimiter=",",
        comments="",
        header="permille,profile,min_plan,neg_plan,min_span,impossible,impossible_arc,min_old1,min_old2,old_bad,old_arc,min_new1,min_new2,new_bad,new_arc,final1,final2,final_bad,final_arc,worst_with80",
    )
    for t in r[-3:]:
        print(t)
    for k in (0, 1, 2):
        a = r[r[:, 1] == k]
        print("thresholds", k, [next(iter(a[a[:, col] > 0, 0]), None) for col in (3, 5, 9, 13)])
