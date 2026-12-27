"""从当前实验档案导出曲线、固件签名和剔除设备标识的状态行。"""

import gzip
import hashlib
import re

import numpy as np

from brake_record import dest
from world import out


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def export():
    batches = [f"brake{i}" for i in range(1, 8)] + ["brake-pad"]
    logs = []
    index = []
    for name in batches:
        d = out / name
        lines = (d / "live/events.log").read_text(errors="replace").splitlines()
        sig = sha(d / "balance_car.bin")
        assert lines[0].split()[-1] == sig
        assert (
            sum(
                "Hash of data verified" in r
                for r in (d / "flash.log").read_text().splitlines()
            )
            == 3
        )
        for p in [
            d / "balance_car.bin",
            d / "slot1.npy",
            d / "slot2.npy",
            d / "live/data.bin",
        ]:
            index.append(sha(p) + "  " + str(p.relative_to(out)))
        logs.append(name + " " + sig)
        for tag in (
            "App version:",
            "ELF file SHA256:",
            "Motors aligned, ready",
            "Xbox connected",
        ):
            hits = [s.split(" ", 2)[-1] for s in lines if tag in s]
            if hits:
                logs.append(hits[0])
        for k in ["S ", "M ", "PAD ", "PWM "]:
            logs.extend(
                [
                    s.split(" ", 2)[2]
                    for s in lines
                    if re.match(r"^\d+\.\d+ -?\d+ " + k, s)
                ][-2:]
            )
    (dest / "status.txt").write_text("\n".join(logs) + "\n")
    for key in ["survey", "sealedbrake", "matched"]:
        (dest / (key + ".csv.gz")).write_bytes(
            gzip.compress((out / (key + ".csv")).read_bytes(), mtime=0)
        )
    curves = []
    jobs = "holda holdb holdc holdd holde holdf holdg holdj holdk holdm holdn holdp holdq holdr stopa stopb stopg holdu holdv holdpad holdnew holdfit holdfit2 stopx stopy parka parkb".split()
    for name in jobs:
        for line in (out / (name + ".log")).read_text(errors="replace").splitlines():
            if line.startswith(name + " "):
                curves.append(line)
    (dest / "training.txt").write_text("\n".join(curves) + "\n")
    keys = [
        "holde/g005",
        "holdb/g030",
        "holdc/g020",
        "holdf/g035",
        "holdr/g015",
        "holdm/g010",
        "holdfit/g020",
        "holdfit2/g025",
        "stopg/g040",
        "parkgrid19",
        "parkgrid37",
        "holda/g048",
    ]
    np.savez_compressed(
        dest / "policies.npz", **{key: np.load(out / (key + ".npy")) for key in keys}
    )
    for k in keys:
        index.append(sha(out / (k + ".npy")) + "  " + k + ".npy")
    (dest / "sha256.txt").write_text("\n".join(index) + "\n")
    files = [
        p
        for k in jobs + batches
        for p in (out / k).rglob("*")
        if p.suffix in (".npy", ".npz", ".pt", ".bin", ".elf", ".log") and p.is_file()
    ]
    (out / "brake/SHA256SUMS").write_text(
        "\n".join(sha(p) + "  " + str(p.relative_to(out)) for p in files) + "\n"
    )


if __name__ == "__main__":
    export()
