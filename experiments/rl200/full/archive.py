"""筛选的实车事件和影像哈希。全部数据留在本地。"""

import hashlib
import re

import numpy as np
from vehicle import read

from sim import out

for n in ["first", "batch1", "batch2"]:
    a, events, net = read(out / n)
    print(
        n,
        len(a),
        "gaps",
        np.sum(np.diff(a.seq) - 1),
        "max age",
        *[abs(a.us.astype("i8") - a[k]).max() for k in ("lus", "rus")],
    )
    print("image", events.splitlines()[0].split()[-1])
    for item in (out / n / "live").glob("*"):
        if item.is_file():
            print(item.name, hashlib.sha256(item.read_bytes()).hexdigest())
    if n != "first":
        print((out / (n + ".txt")).read_text().strip())
        for line in (out / n / "balance_car.map").read_text().splitlines():
            if line.startswith(
                (".iram0.text ", ".iram0.vectors ", ".dram0.bss ", ".dram0.data ")
            ):
                print(line.strip())
        for k in range(3):
            b = a[(net == 1) & (a.owner == k) & (a.infer > 0)]
            if len(b):
                print(
                    "net1 owner",
                    k,
                    len(b),
                    np.percentile(b.infer, [50, 95, 99, 100]),
                    np.percentile(b.total, [50, 95, 99, 100]),
                    (b.total >= 5000).sum(),
                )
    for line in events.splitlines()[-18:]:
        if re.match(r"[0-9.]+ \d+ (STACK|PWM|M |S |>[ lsx]+$)", line):
            print(line.strip())
for line in (out / "restored.log").read_text().splitlines():
    if re.search("IRK|App version|ELF file|Motors aligned", line):
        print(line)
