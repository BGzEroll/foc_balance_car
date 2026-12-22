"""Read only from the sensor-only RAM build and then restore the installed program."""
import argparse
import time
from esptool.cmds import detect_chip,load_ram
from esptool.reset import HardReset

p=argparse.ArgumentParser()
p.add_argument("image")
p.add_argument("--port",default="/dev/ttyACM0")
a=p.parse_args()
s=detect_chip(a.port)
if s.CHIP_NAME!="ESP32-S3":raise RuntimeError("unexpected SoC")
port=s._port
try:
    s.change_baud(460800)
    load_ram(s,a.image)
    port.timeout=.25
    end=time.monotonic()+14
    while time.monotonic()<end:
        line=port.readline()
        if line:
            print(line.decode(errors="replace").rstrip(),flush=True)
            if b"SHADOW_END" in line:break
finally:
    port.baudrate=115200
    port.dtr=False
    HardReset(port)()
    time.sleep(1.8)
    port.reset_input_buffer()
    port.write(b"\nSTOP\nSTATUS\n")
    port.timeout=.7
    print("RESTORE",port.read(1200).decode(errors="replace"))
    port.close()
