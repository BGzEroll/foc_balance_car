"""同一随机根的连续优化轨迹上做权重线搜索，部署时仅使用一个冻结网络。"""

import numpy as np

from world import out

base = np.load(out / "holdr/g015.npy")
for gen in [5, 10, 20]:
    p = np.load(out / f"holdnew/g{gen:03}.npy")
    for i in [1, 2, 3]:
        np.save(out / f"holdline{gen}_{i}.npy", base + (p - base) * (i * 0.25))
