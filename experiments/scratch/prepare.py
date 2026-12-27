"""从仓库归档恢复各个起点和部署文件名。T 为独立的复验目录。"""

import os
import shutil
from pathlib import Path

import numpy as np

out = Path(os.environ["T"])
src = Path(__file__).resolve().parent
for key, weight in np.load(src / "results/roots.npz").items():
    root, step = key.split("_")
    (out / root).mkdir(exist_ok=True, parents=True)
    np.save(out / root / (step + ".npy"), weight)
for name, path in [
    ("first", "rg1/g060"),
    ("other", "rg2/g060"),
    ("em1first", "em1/best"),
    ("revise10", "revise/g010"),
    ("s32pilot", "s32/g016"),
    ("s3final", "s3pol/g042"),
    ("m1final", "m1v/best"),
    ("holdfinal", "holdnet/g020"),
    ("s3final", "s3final"),
]:
    dest = out / (path + ".npy")
    dest.parent.mkdir(exist_ok=True, parents=True)
    shutil.copyfile(src / (name + ".npy"), dest)
