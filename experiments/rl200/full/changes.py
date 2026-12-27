"""模型分层变化，冷启动按实际交互数选最邻近的已存中心。"""

import csv
import json
from pathlib import Path

from select_model import row
from train import extend

from evaluate import actor
from export import python_act
from sim import np, out

p = actor("policy555")[0]
vectors = np.load(Path(__file__).parents[1] / "vectors.npz")["obs"]
for w in [64, 128]:
    ex = extend(p, w)
    delta = abs(python_act(p, vectors) - python_act(ex, vectors, w)).max()
    assert delta < 2e-5
    print("expand", w, delta)
layers = []
curves = []
equal = []
for path in sorted(out.glob("*/params.json")):
    folder = path.parent
    name = folder.name
    if name.startswith("matched_"):
        continue
    c = json.loads(path.read_text())
    w = c["w"]
    d = c["d"]
    best = np.load(folder / "best.npy")
    origin = np.load(folder / "initial.npy")
    v = best - origin
    for ref, diff in [("parent", v)] + (
        [("555", best - p)] if d == 19 and w == 24 and not c["cold"] else []
    ):
        i = 0
        for k, n in zip(
            ["w1", "b1", "w2", "b2", "w3", "b3"], [d * w, w, w * w, w, w * 2, 2]
        ):
            x = diff[i : i + n]
            i += n
            layers.append(
                [
                    name,
                    ref,
                    k,
                    n,
                    "" if c["scale"] else (0 if k == "b3" and c["flags"] & 1 else n),
                    np.count_nonzero(x),
                    np.linalg.norm(x),
                ]
            )
    samples = []
    for line in (out / (name + ".log")).read_text().splitlines():
        a = line.split()
        if len(a) == 8 and a[0] == name:
            curves.append(a + [float(a[2]) * 0.005])
            samples.append((int(a[2]), int(a[1])))
    if c["cold"] and not c["ppo"]:
        count, g = min(samples, key=lambda pair: abs(pair[0] - 640000))
        alias = out / ("matched_" + name)
        alias.mkdir(exist_ok=True)
        np.save(alias / "best.npy", np.load(folder / f"g{g:03}.npy"))
        (alias / "params.json").write_text(path.read_text())
        equal.append([name, count, g, *row(alias.name)[-2:]])
for file, header, data in [
    ("layers", "model ref layer parameters trainable changed l2", layers),
    (
        "curves",
        "model generation effective slots validation best seconds level sim_s",
        curves,
    ),
    ("matched", "model effective generation passed alive", equal),
]:
    with open(file + ".csv", "w") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(header.split())
        writer.writerows(data)
