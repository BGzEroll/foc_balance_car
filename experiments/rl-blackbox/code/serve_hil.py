"""Keep one USB serial file open across RAM download and the packet experiment."""
import argparse
import socket
import time
from pathlib import Path
from esptool.cmds import detect_chip,load_ram
from esptool.reset import HardReset
from hil_client import Client,OUT_LENGTH

def run(opt):
    esp=detect_chip(opt.port)
    if esp.CHIP_NAME!="ESP32-S3":
        raise RuntimeError(f"Expected S3, received {esp.CHIP_NAME}")
    p=esp._port
    try:
        esp.change_baud(460800)
        load_ram(esp,str(opt.image))
        time.sleep(.5)
        p.timeout=.12
        p.reset_input_buffer()
        c=Client(opt.port,serial_obj=p)
        probe=c.call([0.]*16,0)
        print("HIL READY",probe,flush=True)
        if not opt.serve:
            print("HIL SMOKE",c.call([0.]*16,2),flush=True)
            return
        with socket.socket() as server:
            server.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
            server.bind(("127.0.0.1",opt.serve))
            server.listen(1)
            server.settimeout(opt.timeout)
            for _ in range(opt.clients):
                conn,_=server.accept()
                with conn:
                    conn.settimeout(8)
                    stream=conn.makefile("rb")
                    while frame:=stream.read(84):
                        if len(frame)<84:break
                        p.write(frame)
                        answer=p.read(OUT_LENGTH)
                        if answer: conn.sendall(answer)
    finally:
        p.baudrate=115200
        p.dtr=False
        HardReset(p)()
        time.sleep(1.2)
        p.reset_input_buffer()
        p.write(b"\nSTOP\nSTATUS\n")
        p.timeout=.6
        print("RESTORE",p.read(1200).decode(errors="replace"),flush=True)
        p.close()
if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("image",type=Path)
    ap.add_argument("--port",default="/dev/ttyACM0")
    ap.add_argument("--serve",type=int)
    ap.add_argument("--timeout",type=int,default=7200)
    ap.add_argument("--clients",type=int,default=1)
    run(ap.parse_args())
