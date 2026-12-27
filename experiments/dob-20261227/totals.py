"""分开统计有效激励/零目标段、捕获窗口与累计采样量。"""

from metrics import root, save


def totals():
    runs = []
    for name in sorted(root.glob("data/*/log.txt")):
        text = name.read_text().splitlines()
        active = []
        off = False
        for line in text:
            if line.startswith("> "):
                if line.startswith(("> MAP ", "> STATIC ")):
                    off = True
                if line.startswith(("> LAB ", "> CURRENT ", "> STEP", "> TIMING START")):
                    off = False
            if not off:
                active.append(line)
        text = active
        rows = [line.split() for line in text if line.startswith("LOAD ") and "oom" not in line]
        windows = [line.split() for line in text if line.startswith("RT ")]
        w = [line.split() for line in text if line.startswith("WHEEL ")]
        phases = [line.split() for line in text if line.startswith("PHASE ") and len(line.split()) == 4]
        counts = [list(map(int, c.split("/"))) for row in w for c in row[5:]]
        runs.append(
            {
                "name": name.parent.name,
                "boots": sum(s.startswith(("BOOT ", "RESET ")) for s in text),
                "lab": len(rows),
                "lab_s": sum(float(r[4]) for r in rows) / 1000,
                "cmd": sum(int(r[11]) for r in rows),
                "timed": len(windows),
                "timed_s": sum(float(s[1]) for s in windows) * 1.0e-6,
                "firmware_samples": sum(pair[1] for pair in counts),
                "invalid": sum(pair[0] for pair in counts),
                "skip": sum(int(a[1].split("=")[1]) for a in w),
                "late": sum(sum(map(int, a[3].split("=")[1].split("/")[1:])) for a in w),
                "overwrite": sum(int(a[2]) + int(a[3]) for a in phases),
                "stored": len(list(name.parent.glob("*.npz"))),
            }
        )
    save(root / "totals.csv", runs)
    return runs


if __name__ == "__main__":
    a = totals()
    print({k: sum(r[k] for r in a) for k in a[0] if k != "name"})
