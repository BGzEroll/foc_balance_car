"""固件内定时，串口只下发整段参数并在停激励后取数。"""

import argparse
import hashlib
import json
import time
import zlib
from pathlib import Path

import numpy as np
import serial
from serial.tools.list_ports import comports

frame = np.dtype(
    [(k, "<u4") for k in ["us", "seq"]]
    + [(k, "<u2") for k in ["raw", "age", "a", "b", "bus", "phase", "da", "db"]]
    + [(k, "<i2") for k in ["req", "dist", "comp", "ref", "iq", "id", "vd", "vq"]]
    + [("speed", "<f4")]
)
encoder = np.dtype(
    [("us", "<u4"), ("raw", "<u2"), ("age", "<u2"), ("iq", "<f4"), ("speed", "<f4"), ("dist", "<f4")]
)
path_dtype = np.dtype(
    [(k, "<u4") for k in ["seq", "imu", "el", "er", "est", "state", "read", "begin", "end", "issued"]]
    + [("left", "f4"), ("right", "f4")]
    + [
        (side + k, "<u4" if k != "actual" else "<f4")
        for side in "lr"
        for k in ["adopt", "foc", "write", "latch", "t10", "t90", "actual"]
    ]
)
tiny = np.dtype([("dt", "i2"), ("raw", "u2"), ("iq", "i2"), ("req", "i1"), ("comp", "i1")])
win = np.dtype(
    [("us", "u4")] + [(k, "<u2") for k in ["seq", "angle", "da", "db", "plan", "start", "mid", "end"]]
)
root = Path(__file__).parent / "data"


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


class Board:
    def __init__(self, args):
        port = args.port
        if not port:
            (port,) = [p.device for p in comports() if p.vid == 0x1A86 and p.pid == 0x55D3]
        self.s = serial.Serial(None, args.baud, timeout=0.2, exclusive=True)
        self.s.dtr = self.s.rts = False
        self.s.port = port
        self.s.open()
        self.out = root / args.batch
        self.out.mkdir(exist_ok=True)
        self.build = args.build
        self.elf = sha(self.build / "balance_car.elf")
        self.bin = sha(self.build / "balance_car.bin")
        self.log = (self.out / "log.txt").open("a", buffering=1)
        self.resets = args.resets
        self.cfg = ""
        self.text = []
        self.blobs = []
        self.id = ""

    def send(self, line):
        self.s.write((line + "\n").encode())
        print("> " + line, file=self.log)

    def wait(self, prefix, timeout=3):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            line = self.s.readline().decode(errors="replace").strip()
            if not line:
                continue
            if line.startswith("BLOB "):
                _, size, crc = line.split()
                self.s.timeout = 3
                block = self.s.read(int(size))
                self.s.timeout = 0.2
                if len(block) != int(size) or zlib.crc32(block) != int(crc, 16):
                    raise ValueError((line, len(block), hex(zlib.crc32(block))))
                self.blobs.append(block)
            if line.startswith(
                (
                    "STATUS ",
                    "WHEEL ",
                    "CORE ",
                    "PHASE ",
                    "RT ",
                    "TRACE ",
                    "SENSE ",
                    "TIMING ",
                    "SIG ",
                    "DOB ",
                    "LOAD ",
                    "CAP ",
                    "IDENT ",
                    "OUTPUT ",
                    "HEAP ",
                    "STACK ",
                    "ENCODER_CONFIG ",
                    "END ",
                    "BLOB ",
                    "PHSTAT ",
                    "STATE ",
                    "CONTROL ",
                    "ADC ",
                    "CHAIN ",
                    "FAST ",
                    "CURRENT",
                    "CPU ",
                    "COST ",
                    "DIAG ",
                    "LOSS ",
                    "EPOCH ",
                    "EVAL ",
                    "POINT ",
                    "NATIVE",
                    "SAT ",
                    "GAIN ",
                )
            ):
                print(line, file=self.log)
                self.text.append(line)
            if line.startswith(
                ("abort(", "assert failed", "Guru", "REJECTED", "ALLOC_FAIL", "ESP_ERROR_CHECK")
            ):
                raise RuntimeError(line)
            if line.startswith(prefix):
                return line
        raise TimeoutError(prefix)

    def status(self):
        self.send("STATUS")
        l = self.wait("STATUS ")
        if l.split()[3] != "0":
            raise RuntimeError(l)
        return l.startswith("STATUS 1 0 0")

    def sync(self):
        self.send("SYNC")
        print(self.wait("PHSTAT "), flush=True)

    def boot(self):
        for _ in range(self.resets):
            self.s.rts = True
            time.sleep(0.14)
            self.s.rts = False
            print("RESET", self.bin, file=self.log)
            self.wait("ENCODER_CONFIG 1", 5)
            time.sleep(0.35)
            self.send("OUTPUT")
            assert "forced_low=1" in self.wait("OUTPUT ")
            self.sync()
        self.s.rts = True
        time.sleep(0.14)
        self.s.rts = False
        print("BOOT", self.bin, file=self.log)
        self.wait("ENCODER_CONFIG 1", 5)
        for _ in range(30):
            time.sleep(0.8)
            if self.status():
                break
        else:
            raise RuntimeError("not ready")
        time.sleep(0.1)
        self.sync()
        self.send("IDENT")
        self.id = self.wait("IDENT LAB1 ")
        print(self.id, flush=True)
        if self.elf not in self.id:
            raise RuntimeError("unexpected ELF")

    def trial(self, row):
        if not row.strip() or row.startswith("#"):
            return
        if row.startswith("DOB "):
            self.send(row)
            self.cfg = self.wait("DOB ")
            time.sleep(0.12)
            return
        if row.startswith(("MODE ", "PHASE ", "PI ", "ENCODER ")):
            self.send(row)
            self.wait(row.split()[0] + " ")
            return
        if row == "RES":
            self.send("RES")
            self.wait("Shared interrupts:")
            return
        if row == "SYNC":
            self.sync()
            return
        if row == "OFF":
            self.send("ABORT")
            self.wait("END aborted")
            self.send("OUTPUT")
            assert "forced_low=1" in self.wait("OUTPUT ")
            return
        if row == "PROFILE":
            self.send("PROFILE")
            self.wait("END profile", 5)
            return
        if row == "LOSS":
            self.send("LOSS")
            print(self.wait("LOSS "), flush=True)
            return
        label, cmd = row.split(" ", 1)
        path = self.out / (label + ".npz")
        if path.exists():
            return
        self.text = []
        self.blobs = []
        print(label, cmd, flush=True)
        self.send("TIMING START")
        self.wait("TIMING STARTED")
        self.send(cmd)
        report = ""
        if cmd.startswith("LAB "):
            report = self.wait("LOAD ", float(cmd.split()[5]) / 1000 + 8)
        elif cmd.startswith("CURRENT "):
            self.wait("CURRENT_END", 8)
        else:
            self.wait("END ", 10)
        self.send("TIMING END")
        self.wait("WHEEL ")
        self.wait("WHEEL ")
        offline = cmd.startswith(("MAP ", "STATIC "))
        if not offline:
            self.status()
        if offline or cmd.startswith("LAB ") and int(cmd.split()[6]) and "oom" not in report:
            for attempt in range(8):
                self.blobs = []
                self.send("FETCH")
                try:
                    self.wait("FETCHED", 5)
                    break
                except (TimeoutError, ValueError) as e:
                    print("retry", e, flush=True)
                    time.sleep(1)
                    self.s.reset_input_buffer()
            else:
                raise OSError("capture lost")
        caps = [t.split() for t in self.text if t.startswith("CAP ")]
        again = False
        if cmd == "STEP":
            points = [l.split() for l in self.text if l.startswith("POINT ")]
            if len(points) != 500 or any(len(r) != 7 for r in points):
                print("incomplete step", label, len(points), flush=True)
                again = len(label) < 9
        arrays = {}
        if caps:
            cap = caps[0]
            print("frames", cap[6:8], flush=True)
            if int(cap[2]) == 1:
                for i in range(2):
                    arrays["lr"[i]] = np.frombuffer(self.blobs[i], frame)
                    assert len(arrays["lr"[i]]) == int(cap[6 + i])
            elif int(cap[2]) == 2:
                arrays["e"] = np.frombuffer(self.blobs[0], encoder)
            elif int(cap[2]) == 3:
                arrays["path"] = np.frombuffer(self.blobs[0], path_dtype)
            elif int(cap[2]) == 4:
                for i in range(2):
                    arrays["lr"[i]] = np.frombuffer(self.blobs[i], tiny)
            elif int(cap[2]) == 5:
                arrays["win"] = np.frombuffer(self.blobs[0], win).reshape(2, -1)
            elif int(cap[2]) == 6:
                arrays["adc"] = np.frombuffer(self.blobs[0], "<u2").reshape(-1, 5, 2)
            elif int(cap[2]) == 7:
                buf = self.blobs[0]
                arrays["hist"] = np.frombuffer(buf, "u2", 16384).reshape(2, 2, 4096)
                arrays["total"] = np.frombuffer(buf, "u4", 2, 32768)
                arrays["event"] = np.frombuffer(
                    buf,
                    np.dtype(
                        [("us", "u4")]
                        + [(k, "u2") for k in ["a", "b", "bus", "phase", "da", "db"]]
                        + [(k, "i2") for k in ["iq", "id", "dist", "comp"]]
                    ),
                    512,
                    32776,
                ).reshape(2, 256)
        np.savez_compressed(
            path,
            meta=json.dumps(
                {"ident": self.id, "bin": self.bin, "cmd": cmd, "dob": self.cfg, "log": self.text}
            ),
            **arrays,
        )
        if again:
            self.trial(label + "r STEP")

    def run(self, path):
        for row in path.read_text().splitlines():
            self.trial(row)

    def close(self):
        self.send("STOP")
        self.wait("END stopped")
        self.send("ABORT")
        self.wait("END aborted")
        self.send("OUTPUT")
        shutdown = self.wait("OUTPUT ")
        print(shutdown, flush=True)
        self.send("STATUS")
        print(self.wait("STATUS "), flush=True)
        self.s.close()
        if "forced_low=1" not in shutdown:
            raise RuntimeError(shutdown)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("batch")
    parser.add_argument("build", type=Path)
    parser.add_argument("jobs", type=Path)
    parser.add_argument("--port")
    parser.add_argument("--resets", type=int, default=0)
    parser.add_argument("--baud", type=int, default=1500000)
    args = parser.parse_args()
    b = Board(args)
    try:
        b.boot()
        if args.jobs.is_dir():
            while not (args.jobs / "quit").exists():
                for path in sorted(args.jobs.glob("*.job")):
                    b.run(path)
                    path.rename(path.with_suffix(".done"))
                time.sleep(0.2)
        else:
            b.run(args.jobs)
    finally:
        b.close()
