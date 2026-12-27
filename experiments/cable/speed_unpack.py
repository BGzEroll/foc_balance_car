"""在独立的 T 中展开速度复验的模型，与 unpack.py 一起用。"""

import json
import os
from pathlib import Path

import numpy as np

root = Path("results/speed")
cfg = json.loads((root / "actors.json").read_text())
for name, p in np.load(root / "actors.npz").items():
    f = Path(os.environ["T"]) / (name + ".npy")
    f.parent.mkdir(parents=True, exist_ok=True)
    np.save(f, p)
    (f.parent / "actor.json").write_text(json.dumps(cfg[name], indent=2) + "\n")
