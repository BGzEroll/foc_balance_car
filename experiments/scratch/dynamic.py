"""独立检查全幅反向与同一轮地相位下的上限。输出有符号时延与撤销后制动行程。"""

import numpy as np

from bench import classify, distribution, params, scenario_set, wr
from world import run


def first(t):
    return np.argmax(t) * 0.005 if np.any(t) else np.nan


def check():
    for name in ("lqi", "555", "fit2", "first", "s3final", "holdfinal", "holdlate"):
        p = params(name)
        for j in range(6):
            for i, (key, cmd) in enumerate(scenario_set(j)):
                if key not in (
                    "fast",
                    "release",
                    "reverse",
                    "short",
                    "step",
                    "axis4_both",
                    "crawl0.052",
                    "crawl0.02",
                    "churn",
                ):
                    continue
                index = i - 2 if key == "axis4_both" else i
                c = distribution(970010 + j + 100 * index, j >= 4)
                if key == "churn":
                    c[18] = 1
                y = run(p[0], c, cmd, *p[1:])[0]
                status = classify(y, len(cmd))
                f = y[:, 1]
                v = y[:, 18]
                t = {
                    "fast": 200,
                    "step": 200,
                    "release": 200,
                    "reverse": 160,
                    "short": 160,
                }.get(key, 140)
                first_command = np.sign(f[t])
                a = y[t:, 11:13].mean(1)
                base = y[t - 20 : t, 11:13].mean(1)
                release = 922 if key == "fast" else 610
                brake = (
                    abs(y[release:, 17] - y[release, 17]).max()
                    if key in ("fast", "step", "release") and len(y) > release
                    else np.nan
                )
                reverse = (
                    y[610:922, 18] * (-first_command) if key == "fast" else np.array([])
                )
                yield dict(
                    model=name,
                    case=key,
                    j=j,
                    status=status,
                    seconds=len(y) * 0.005,
                    start_iq=first(abs(a - base.mean()) > max(0.04, 3 * base.std())),
                    opposite=first(first_command * v[t:] < -0.01),
                    same=first(first_command * v[t:] > 0.01),
                    gain=np.dot(v, f) / np.dot(f, f) if np.any(f) else np.nan,
                    reversal_zero=first(reverse > 0),
                    reversal_half=first(reverse > 0.45),
                    brake=brake,
                    peak=abs(v).max(),
                    angle=abs(y[:, 19]).max(),
                    iq_peak=abs(y[:, 13:15]).max(),
                )


if __name__ == "__main__":
    wr("results/dynamic.csv", list(check()))
