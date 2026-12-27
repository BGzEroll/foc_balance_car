import csv
import gzip
import hashlib
import json
from pathlib import Path

from read import read

from checks import batches
from engine import np, out
from metrics import write

d = Path("results")


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


keys = [
    "candidateA/g024",
    "balanced/g016",
    "catch/g008",
    "fine1/g018",
    "control/g008",
    "a20/g012",
    "b22/g012",
    "c26/g012",
    "instantB/g024",
    "memoryB/g024",
    "historyC/g024",
    "baux/g012",
    "lock/g012",
    "candidateB/g032",
    "rb/g015",
    "adjust/g005",
    "driveB/start",
    "mb15_10/start",
    "middle5/start",
]
keys += [f"random{n}_{seed}/g008" for n in (20, 22, 26) for seed in (7351, 7352)]
keys += ["fine2/g018", "steerPPO/g016"]
cfg = {}
bundle = {}
checks = []
for k in keys:
    f = out / (k + ".npy")
    bundle[k] = np.load(f)
    checks.append(digest(f) + "  " + str(f.relative_to(out)))
    cfg[k] = json.loads((f.parent / "actor.json").read_text())
np.savez_compressed(d / "models.npz", **bundle)
(d / "models.json").write_text(json.dumps(cfg, indent=2) + "\n")
for f in (
    "diagnostic",
    "paired",
    "final",
    "verify",
    "feedback",
    "microtest",
    "eval1",
    "eval2",
    "eval3",
    "eval4",
    "evalB",
    "preA",
    "mdev",
    "catch0",
    "steer",
    "steering_test",
):
    p = out / (f + ".csv")
    if p.exists():
        (d / (f + ".csv.gz")).write_bytes(gzip.compress(p.read_bytes(), mtime=0))
log = []
stats = []
traj = {}
motion = []
for name in batches + ["restored"]:
    root = out / name
    lines = (root / "live/events.log").read_text(errors="ignore").splitlines()
    assert digest(root / "balance_car.bin") == lines[0].split()[-1]
    for f in [
        root / "balance_car.bin",
        root / "live/data.bin",
        *root.glob("slot[12].npy"),
    ]:
        checks.append(digest(f) + "  " + str(f.relative_to(out)))
    log.append(name)
    for tag in [
        "App version:",
        "ELF file SHA256",
        "ready",
        " STACK ",
        " S ",
        " M ",
        " PWM ",
        " PAD ",
    ]:
        q = [s for s in lines if tag in s and len(s) < 165]
        log += q[-(2 if tag in (" M ", " PWM ") else 1) :]
    if name == "restored":
        continue
    a = read(name)
    a = a[np.flatnonzero(a.owner == 2)[0] :]
    traj[name + "_rise"] = a[:450]
    for b in np.split(a, np.flatnonzero(np.diff(a.forward) != 0) + 1):
        if b.key[0] == ord("K") and b.forward[0] != 0:
            motion.append(
                dict(
                    batch=name,
                    seq=b.seq[0],
                    n=len(b),
                    f=b.forward[0],
                    mean=b.v.mean(),
                    x=np.ptp(b.x),
                    ripple=b.v[-150:].std(),
                    yaw=b.yr[-150:].std(),
                )
            )
    for r in csv.DictReader(open(d / "ground.csv")):
        if (
            r["batch"] != name
            or r["n"] != "600"
            or r["key"] not in "LR"
            or r["status"] != "ok"
        ):
            continue
        seq = int(r["seq"])
        if name in ("cable0", "cableC", "repeat"):
            traj[name + "_" + str(seq)] = a[(a.seq >= seq - 20) & (a.seq < seq + 1220)]
write(d / "micro.csv", motion)
np.savez_compressed(d / "road.npz", **traj)
(d / "status.txt").write_text("\n".join(log) + "\n")
(d / "sha256.txt").write_text("\n".join(checks) + "\n")
for job in sorted(out.glob("*/job.json")):
    spec = json.loads(job.read_text())
    lines = (out / (job.parent.name + ".log")).read_text().splitlines()
    spec.setdefault("encoding", 0)
    peak = max([int(z) for z in lines if z.isdecimal()] + [0])
    for x in lines:
        if x.startswith(job.parent.name + " "):
            stats.append(
                dict(
                    **spec,
                    cgroup_peak=peak,
                    **dict(
                        zip(
                            "epoch steps seconds sim_seconds terminal active tension braking parked torch_mib drive yaw brake hold hf lift aux_mse".split(),
                            x.split()[1:],
                        )
                    ),
                )
            )
write(d / "training.csv", stats)
for f in ["cold", "rb", "rc", "adjust", "adjustC"]:
    with (d / "search.txt").open("w" if f == "cold" else "a") as fp:
        for x in (out / (f + ".log")).read_text().splitlines():
            if x.startswith(f):
                print(x, file=fp)
