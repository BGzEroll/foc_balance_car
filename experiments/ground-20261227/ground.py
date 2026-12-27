"""交互采集。打开串口可能触发标定。仅在现场确认后手工输入 RUN，完成后仍保持平衡。"""

import argparse
import hashlib
import select
import sys
import time
from pathlib import Path

import serial
from serial.tools.list_ports import comports

p = argparse.ArgumentParser()
p.add_argument("name")
p.add_argument("image", type=Path)
a = p.parse_args()
(port,) = [d.device for d in comports() if (d.vid, d.pid) == (0x1A86, 0x55D3)]
s = serial.Serial(None, 115200, timeout=0, exclusive=True)
s.dtr = s.rts = False
s.port = port
log = Path(__file__).with_name(a.name + ".log").open("x", buffering=1)
print("IMAGE", hashlib.sha256(a.image.read_bytes()).hexdigest(), file=log)
buf = b""
count = 0
with s, log:
    s.rts = True
    time.sleep(0.15)
    s.rts = False
    while True:
        ready = select.select([sys.stdin, s], [], [])[0]
        if sys.stdin in ready:
            cmd = sys.stdin.readline()
            if not cmd or cmd.strip() == "QUIT":
                break
            print(f"{time.time():.6f} > {cmd.strip()}", file=log)
            s.write(cmd.encode())
        if s in ready:
            buf += s.read(s.in_waiting or 1)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode(errors="replace").strip()
                if not text:
                    continue
                print(f"{time.time():.6f} {text}", file=log)
                if text[0].isdigit() and "," in text:
                    count += 1
                    if count % 50 != 1:
                        continue
                print(text, flush=True)
