"""仅向指定的独立复验目录展开归档。"""

import json
import os
import shutil
from pathlib import Path

import numpy as np

d = Path(os.environ["T"])
d.mkdir(exist_ok=True, parents=True)
cfg = json.loads(Path("results/models.json").read_text())
for key, p in np.load("results/models.npz").items():
    target = d / (key + ".npy")
    target.parent.mkdir(parents=True, exist_ok=True)
    np.save(target, p)
    (target.parent / "actor.json").write_text(json.dumps(cfg[key], indent=2) + "\n")
shutil.copy("../scratch/holdbrake.npy", d)
(d / "m1v").mkdir(exist_ok=True)
shutil.copy("../scratch/m1final.npy", d / "m1v/best.npy")
