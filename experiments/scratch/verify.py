"""对照首次实测计算的表和独立复验目录，模型编号允许由子路径改成归档名。"""

import gzip
from pathlib import Path

from world import out

files = sorted((out / "blind").glob("*/*.csv"))
for f in files:
    if (out / "repro/blind").exists():
        g = out / "repro" / f.relative_to(out)
        x = f.read_text().splitlines()
    else:
        g = f
        with gzip.open(Path("results") / (f.name + ".gz"), "rt") as src:
            x = [next(src).strip()] + [
                s.strip() for s in src if s.split(",")[0] == f.parent.name
            ]
    y = g.read_text().splitlines()
    n = len(x[0].split(","))
    assert len(x) == len(y), (f, len(x), len(y))
    assert all(a.split(",")[1:] == b.split(",")[1:n] for a, b in zip(x, y)), f
assert files
print("reproduced", len(files))
