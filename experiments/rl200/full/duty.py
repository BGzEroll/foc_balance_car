"""统计串行、同步到主机的工作区间。GPU 实际忙时间小于等于包含主机调度的同步时间。"""

import os
from pathlib import Path

import numpy as np

for k in ["initial", "audit", "1451"]:
    a, b = np.loadtxt(Path(os.environ["T"]) / (k + ".time")).T
    cost = np.cumsum(b - a)
    print(
        k,
        len(a),
        round(cost[-1], 3),
        round(b[-1] - a[0], 3),
        round(cost[-1] / (b[-1] - a[0]), 4),
        np.round(np.percentile((b - a) * 1000, [50, 99, 100]), 3),
    )
    for seconds in (1, 5, 10):

        def integral(t, a=a, b=b, cost=cost):
            return np.interp(
                t,
                np.column_stack((a, b)).ravel(),
                np.column_stack((cost - (b - a), cost)).ravel(),
            )

        t = np.r_[b, a + seconds]
        print(seconds, np.max(integral(t) - integral(t - seconds)) / seconds)
