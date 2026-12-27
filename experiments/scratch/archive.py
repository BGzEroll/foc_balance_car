"""在本地原始档案上生成可公开复核的数据包。保留全部有效行，索引不包含私有设备信息。"""

import csv
import gzip
import hashlib
import re
from pathlib import Path

import numpy as np

from bench import wr
from world import out

dest = Path("results")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def combine(files, name):
    files = sorted(files)
    text = files[0].read_text().splitlines()[0] + "\n"
    for f in files:
        text += f.read_text().split("\n", 1)[1]
    (dest / name).write_bytes(gzip.compress(text.encode(), mtime=0))


def logs():
    curves = []
    distributions = []
    summary = []
    for f in sorted(out.glob("*/stats.npy")):
        name = f.parent.name
        stats = np.load(f)
        for j, level in enumerate(stats):
            for kind, vec in zip(["drawn", "alive"], level):
                if vec[0]:
                    distributions.append([name, j, kind, *vec])
        log = (out / (name + ".log")).read_text(errors="replace").splitlines()
        lines = [r.split() for r in log if r.startswith(name + " ")]
        if len(lines[-1]) != 13:
            continue
        curves.extend(lines)
        peak = max([int(z) for z in log if z.isdecimal()] + [0])
        assert int(lines[-1][3]) == stats[:, 1, 0].sum()
        summary.append(
            dict(
                job=name,
                steps=lines[-1][3],
                slots=lines[-1][4],
                seconds=lines[-1][5],
                steps_s=round(int(lines[-1][3]) / float(lines[-1][5])),
                torch_mib=max(int(z[11]) for z in lines),
                cgroup_bytes=peak,
                oom_kill=sum(
                    int(z.split()[1]) for z in log if z.startswith("oom_kill ")
                ),
                overflow=sum(int(z[10]) for z in lines),
            )
        )
    for name, rows, cols in [
        (
            "curriculum",
            distributions,
            "job stage type frames zero micro slow fast spin both disturbance minus_minus minus_plus plus_minus plus_plus",
        ),
        (
            "learning",
            curves,
            "job epoch stage steps slots elapsed sim update reward_s terminal overflow torch_mib loss",
        ),
    ]:
        with (dest / (name + ".csv")).open("w") as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(cols.split())
            w.writerows(rows)
    wr(dest / "resources.csv", summary)
    roots = {}
    for name in ["g1", "g2", "m1", "m2"]:
        for stage in ["random", "warm"]:
            roots[name + "_" + stage] = np.load(out / name / (stage + ".npy"))
    np.savez_compressed(dest / "roots.npz", **roots)
    files = sorted(Path(".").glob("*.npy")) + [
        out / k / (v + ".npy")
        for k in ["g1", "g2", "m1", "m2"]
        for v in ["random", "warm"]
    ]
    files += [
        out / f"fresh{i}" / v
        for i in [1, 2, 3]
        for v in [
            "slot1.npy",
            "slot2.npy",
            "balance_car.bin",
            "frozen.npy",
            "specs.npy",
            "live/data.bin",
        ]
    ]
    files.append(out.parent / "rl200/fixed/balance_car.bin")
    (dest / "hashes.txt").write_text(
        "".join(
            digest(p)
            + "  "
            + str(p.relative_to(out.parent) if p.is_absolute() else p)
            + "\n"
            for p in files
        )
    )
    lines = []
    for name in ("fresh1", "fresh2", "fresh3"):
        a = (out / name / "live/events.log").read_text(errors="replace").splitlines()
        assert digest(out / name / "balance_car.bin") == a[0].split()[-1]
        lines.append(
            name + " " + a[0].split()[-1] + "\n" + (out / (name + ".audit")).read_text()
        )
        for tag in ["STACK ", "S ", "M ", "PWM "]:
            group = [
                s.split(" ", 2)[-1] for s in a if re.match(r"^\d+\.\d+ -?\d+ " + tag, s)
            ]
            lines += group[-(2 if tag in ("PWM ", "M ") else 1) :]
    lines += [
        s
        for s in (out / "restore.log").read_text(errors="replace").splitlines()
        if any(
            k in s
            for k in [
                "App version:",
                "ELF file SHA256",
                "Motors aligned",
                "Failed to persist local IRK",
            ]
        )
    ]
    (dest / "board.txt").write_text("\n".join(lines) + "\n")
    with (dest / "search.log").open("w") as f:
        for (
            key
        ) in "g1 g2 m1 m2 gru1 gru2 mlp1 mlp2 m1h m1v s32 hold1 hold2 hold3".split():
            for line in (
                (out / (key + (".seed" if len(key) == 2 else ".log")))
                .read_text()
                .splitlines()
            ):
                if line.startswith(key + " "):
                    print(line, file=f)


def index():
    files = [
        p
        for p in sorted(out.rglob("*"))
        if p.is_file()
        and p.relative_to(out).parts[0]
        not in ["repro", "sealed", "board", "lab", "raw"]
        and p.suffix
        in [
            ".csv",
            ".npz",
            ".npy",
            ".pt",
            ".elf",
            ".bin",
            ".gate",
            ".audit",
            ".log",
            ".flash",
            ".map",
        ]
    ]
    (out / "SHA256SUMS").write_text(
        "".join(digest(p) + "  " + str(p.relative_to(out)) + "\n" for p in files)
    )


if __name__ == "__main__":
    logs()
    combine(out.glob("*.paired.csv"), "counterfactual.csv.gz")
    combine(out.glob("regression_*.csv"), "legacy.csv.gz")
    combine(out.glob("compare_*.csv"), "feedback.csv.gz")
    for key in "overview drive recovery sine changes".split():
        combine((out / "repro/blind").glob("*/" + key + ".csv"), key + ".csv.gz")
    index()
