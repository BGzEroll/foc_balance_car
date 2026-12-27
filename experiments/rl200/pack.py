"""在本地保留完整流，在 Git 保留成对段、起立段和重算输入。"""

import os
from pathlib import Path

import numpy as np

from logs import read

t = Path(os.environ["T"])
a = read(t / "ab1")
keep = (a.mode == 2) | (a.mode == 1) | (a.key == 122)
keep = np.convolve(keep.astype(int), np.ones(7), "same") > 0
np.savez_compressed("ground.npz", a=a[keep], missing=int(a.seq[-1] + 1) - len(a))
