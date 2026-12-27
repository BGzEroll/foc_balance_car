"""独占 UART，显式复位。保存完整 200 Hz 记录和命令索引，退出前人工核对停止状态。"""

import argparse
import base64
import hashlib
import select
import struct
import sys
import time
import zlib
from pathlib import Path

import serial
from serial.tools.list_ports import comports

p = argparse.ArgumentParser()
p.add_argument("image", type=Path)
p.add_argument("out", type=Path)
a = p.parse_args()
a.out.mkdir(exist_ok=False, parents=True)
(port,) = [d.device for d in comports() if (d.vid, d.pid) == (0x1A86, 0x55D3)]
s = serial.Serial(None, 1500000, timeout=0, exclusive=True)
s.dtr = s.rts = False
s.port = port
buf = b""
seq = -1
with (
    s,
    (a.out / "data.bin").open("wb") as raw,
    (a.out / "events.log").open("w", buffering=1) as log,
):

    def msg(line):
        print(time.time(), seq, line, file=log)
        if not line.startswith("TEST "):
            print(seq, line[:135], flush=True)

    msg(hashlib.sha256(a.image.read_bytes()).hexdigest())
    s.rts = True
    time.sleep(0.15)
    s.rts = False
    while True:
        ready = select.select([sys.stdin, s], [], [])[0]
        if sys.stdin in ready:
            cmd = sys.stdin.readline().strip()
            if cmd == "quit":
                break
            msg("> " + cmd)
            s.write(cmd.encode())
        if s in ready:
            buf += s.read(s.in_waiting or 1)
            while b"\n" in buf:
                b, buf = buf.split(b"\n", 1)
                b = b.strip()
                if not b:
                    continue
                if b.startswith(b"$") and len(b) == 241:
                    try:
                        packet = base64.b64decode(b[1:], validate=True)
                    except ValueError:
                        msg("bad packet")
                        continue
                    if zlib.crc32(packet[:176]) != int.from_bytes(
                        packet[176:], "little"
                    ):
                        msg("crc fail")
                        continue
                    b = b"@" + packet[:176].hex().encode()
                if b.startswith(b"@") and len(b) in (353,):
                    d = bytes.fromhex(b[1:].decode())
                    (n,) = struct.unpack_from("<I", d)
                    if n != seq + 1:
                        msg("gap " + str(n))
                    seq = n
                    raw.write(d)
                    if n % 50 == 0:
                        raw.flush()
                else:
                    msg(b.decode(errors="replace")[:170])
