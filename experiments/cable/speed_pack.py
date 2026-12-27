"""从本地实验记录提取板端核对表、事件窗口和可复算的精简归档。"""

import gzip
import hashlib
import json
import shutil
from pathlib import Path

from numpy.lib.recfunctions import repack_fields
from read import read

from checks import check
from engine import model, np, out
from ground import events
from metrics import write

d = Path("results/speed")
d.mkdir(parents=True, exist_ok=True)


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


ident = []
traces = {}
ground = []
names = ["speedC", "speedG", "speedS", "speedM", "speedT"]
for n in names:
    path = out / n
    a = read(n)
    active = a[a.mode == 2]
    trial = check(n)
    trial.update(
        active=len(active),
        s=(active.us[-1] - active.us[0]) * 1e-6,
        raw=sha(path / "live/data.bin"),
    )
    ident.append(trial)
    t = a[a.owner == 2][:580]
    traces[n + "_rise"] = t
    for q in events(n, "ABFJOSLRXYZM", "speed/combined.csv", catch=True):
        ground.append(q)
        if q["n"] == 1000:
            i = q["seq"]
            b = a[(a.seq >= i - 25) & (a.seq < i + 1560)]
            traces[n + "_" + str(i)] = b[
                [
                    "seq",
                    "us",
                    "key",
                    "forward",
                    "turn",
                    "pitch",
                    "v",
                    "x",
                    "yr",
                    "ul",
                    "ur",
                    "liq",
                    "riq",
                ]
            ].copy()
    print(
        n,
        trial["s"],
        trial["gaps"],
        trial["rise_peak"],
        trial["replay"],
        trial["action_diff"],
    )
write(d / "board.csv", ident)
write(d / "ground.csv", ground)
np.savez_compressed(d / "road.npz", **{k: repack_fields(v) for k, v in traces.items()})
models = [
    "linear3/best",
    "linear4/best",
    "gated/best",
    "trail/best",
    "memory/best",
    "slope/g000",
    "fine/best",
    "motion/g006",
    "touch/g004",
]
params = {}
for k in models:
    p, cfg = model(k + ".npy")
    params[k] = p
np.savez_compressed(d / "actors.npz", **params)
(d / "actors.json").write_text(
    json.dumps({k: vars(model(k + ".npy")[1]) for k in models}, indent=2) + "\n"
)
with (d / "firmware.txt").open("w") as f:
    for n in [*names, "c-pad", "t-pad", "speedRestored"]:
        path = out / n
        for label in ["balance_car.bin", "slot2.npy"]:
            if (path / label).exists():
                print(sha(path / label), n + "/" + label, file=f)
        if (path / "live").exists():
            lines = (path / "live/events.log").read_text(errors="ignore").splitlines()
            for line in lines:
                if (
                    any(
                        v in line
                        for v in [
                            "App version:",
                            "ELF file SHA256:",
                            "Motors aligned, ready",
                            " S ",
                            " M 0 fault=",
                            " M 1 fault=",
                            " PWM n=",
                            " PAD connected=",
                            " PEAK ",
                            " > ",
                        ]
                    )
                    and "$" not in line
                ):
                    print(line, file=f)
for n in ["linear3", "linear4", "gated", "trail", "memory", "slope", "fine"]:
    shutil.copyfile(out / (n + ".log"), d / (n + ".txt"))
for n in ["blend", "lead", "slow", "mid", "motion", "touch"]:
    shutil.copyfile(out / n / "cost.csv", d / (n + ".csv"))
for n in [
    "speed_hold",
    "holdout",
    "more_park",
    "testshort",
    "final_match",
    "touch_match",
    "validation",
    "probeT",
]:
    (d / (n + ".csv.gz")).write_bytes(
        gzip.compress((out / (n + ".csv")).read_bytes(), mtime=0)
    )
