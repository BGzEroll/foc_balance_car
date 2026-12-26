"""加载 ESP-IDF 环境后运行。参数为 name=xxx.elf，二进制与 ELF 同目录。"""

import csv
import hashlib
import subprocess
import sys
from pathlib import Path

writer = csv.writer(sys.stdout, lineterminator="\n")
writer.writerow(
    [
        "build",
        "iram_text_with_vectors",
        "dram_data",
        "dram_bss",
        "dram_total",
        "flash_text",
        "flash_rodata",
        "image",
        "partition_free",
        "sha256",
    ]
)
for item in sys.argv[1:]:
    name, file = item.split("=", 1)
    elf = Path(file)
    layout = subprocess.check_output(["xtensa-esp32s3-elf-size", "-A", elf], text=True)
    sections = {
        row.split()[0]: int(row.split()[1])
        for row in layout.splitlines()
        if row.startswith(".")
    }
    raw = elf.with_suffix(".bin").read_bytes()
    writer.writerow(
        [
            name,
            sections[".iram0.vectors"] + sections[".iram0.text"],
            sections[".dram0.data"],
            sections[".dram0.bss"],
            sections[".dram0.data"] + sections[".dram0.bss"],
            sections[".flash.text"],
            sections[".flash.rodata"],
            len(raw),
            1048576 - len(raw),
            hashlib.sha256(raw).hexdigest(),
        ]
    )
