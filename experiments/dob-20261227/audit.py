"""在仓库根目录或本目录运行。仅核对归档数据，不打开串口。"""

import csv
import json
import zipfile
from pathlib import Path

import numpy as np

base = Path(__file__).resolve().parent
folder = base / "data"


def table(name):
    with (base / (name + ".csv")).open() as f:
        return list(csv.DictReader(f))


def check():
    ids = {r["build"]: r["sha256"] for r in table("layout")}
    files = sorted(folder.glob("*/*.npz"))
    for file in files:
        with zipfile.ZipFile(file) as archive:
            assert archive.testzip() is None, file
        with np.load(file, allow_pickle=False) as z:
            meta = json.loads(str(z["meta"]))
            log = (file.parent / "log.txt").read_text()
            assert meta["ident"] in log and meta["bin"] in log, file
            if "path" in z:
                path = z["path"]
                assert np.all(np.diff(path["seq"]) == 1)
                for wheel, side in [("left", "l"), ("right", "r")]:
                    assert np.allclose(path[wheel], path[side + "actual"])
                    assert (path[side + "latch"] >= path[side + "write"]).all()
    for name, key in [
        ("caller", "caller"),
        ("direct", "direct"),
        ("default", "default"),
        ("q10", "q10"),
        ("q9", "q9"),
        ("q7", "q7-q8"),
        ("q8", "q7-q8"),
        ("irqtest", "irq"),
    ]:
        log = (folder / name / "log.txt").read_text()
        assert ids[key] in log
        assert "forced_low=1" in log.split("> ABORT")[-1], name
    for p in base.glob("*.csv"):
        with p.open() as file:
            rows = list(csv.reader(file))
        assert all(len(r) == len(rows[0]) for r in rows), p
    summary = [r for r in table("timing") if r["batch"] == "q10"]
    assert sum(int(r["l_n"]) + int(r["r_n"]) for r in summary) == 4435908
    for r in summary:
        for key in ("invalid", "skip", "late", "overwrite"):
            assert int(r["l_" + key]) == int(r["r_" + key]) == 0, (r["label"], key)
    assert len(table("low-speed")) == 21 and len(table("levels")) > 0
    assert len([r for r in table("phases") if r["batch"] == "default"]) == 3
    print(len(files), "NPZ，命令序号、双轮目标、构建、统计和关断核验通过")


if __name__ == "__main__":
    check()
