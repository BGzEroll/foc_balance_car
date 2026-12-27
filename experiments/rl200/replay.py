"""编译真实控制任务的单步副本，仅替换板级 I/O 与事件循环。"""

import subprocess as sp
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parents[2]
main = root / "firmware/main"


def extract(src):
    core = src[
        src.index("namespace balance") : src.index(
            "    /**\n     * @brief 在 Core 0 创建"
        )
    ]
    core = (
        core.replace("void control_task(void*)", "void tick()")
        .replace("session control{};", "static session control{};")
        .replace("while(true)", "for(int once=0;once<1;once++)")
    )
    return core + src[src.index("    void start()") :]


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        for name, src in [
            (
                "original",
                sp.check_output(
                    ["git", "show", "fed8677:firmware/main/balance.cpp"],
                    cwd=root,
                    text=True,
                ),
            ),
            ("fixed", (main / "balance.cpp").read_text()),
        ]:
            exe = Path(tmp) / name
            sp.run(
                ["g++", "-std=c++17", "-O2", "-I", main, "-x", "c++", "-o", exe, "-"],
                input=(
                    Path(__file__)
                    .with_name("replay.cpp")
                    .read_text()
                    .replace("// INSERT", extract(src))
                ),
                text=True,
                check=True,
            )
            print(name, flush=True)
            sp.run([exe, name], check=True)
