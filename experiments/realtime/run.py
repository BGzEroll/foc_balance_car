"""已架空双轮的台架使用。串口只传配置和结束后的统计，保留启动故障。"""
import argparse
import hashlib
from pathlib import Path
import time
import serial
from serial.tools import list_ports


def matrix(suite):
    if suite=='budget':
        for hz,extra in [(200,[4250,4500,4750,4900,5000]),
                         (500,[1600,1700,1800,1900]),
                         (250,[3250,3750,3900]),(100,[5000,7000,8500,9000,9500,9800])]:
            for us in sorted([0,250,500,1000,1500,2000,2500,3000,3500,4000]+extra):
                yield f'LOAD {hz} {us} 16 1000 0 3 .16 5'
    elif suite=='memory':
        for mixed in (0,1):
            for kib in (1,4,16,32,64,96,112,128,144):
                yield f'LOAD 200 3000 {kib} 1500 {mixed} 3 .25 6'
    elif suite=='quality':
        for dec in [2,1]:
            yield f'MODE {dec} 3 1'
            for scale in [1,1.2,1.4,1.5]:
                yield 'PI'+f' {scale}'*4
                yield 'CURRENT Q'
        yield 'PI 1 1 1 1'
        for mask in (1,2,3):
            yield f'LOAD 200 0 4 2000 0 {mask} .6 5'
        for mode in (0,1,2,3):
            yield f'MODE 1 {mode} 1'
            yield 'LOAD 200 0 4 3000 0 3 1.25 2'
        for pred in (0,1,2):
            yield f'MODE 1 3 {pred}'
            yield 'LOAD 200 1000 4 3000 0 3 .6 5'
            yield 'LOAD 200 1000 4 3000 0 3 1.25 2'
    elif suite=='imu':
        yield 'LOAD 200 0 4 2000 0 3 0 5'
        yield 'LOAD 200 2000 16 3000 1 3 .65 4'
    else:
        yield from Path(suite).read_text().splitlines()


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('suite')
    parser.add_argument('output',type=Path)
    parser.add_argument('binary',type=Path)
    parser.add_argument('--port')
    parser.add_argument('--telemetry',type=float,default=0)
    args=parser.parse_args()
    if not args.port:
        args.port,=[p.device for p in list_ports.comports() if (p.vid,p.pid)==(0x1a86,0x55d3)]
    out=args.output.open('x',buffering=1)
    print(hashlib.sha256(args.binary.read_bytes()).hexdigest(),file=out)
    dev=serial.Serial(None,115200,timeout=.05,exclusive=True)
    dev.dtr=dev.rts=False
    dev.port=args.port
    dev.open()
    dev.rts=True
    time.sleep(.1)
    dev.rts=False
    start=time.monotonic()
    def send(cmd):
        dev.write((cmd+'\n').encode())
        if cmd!='STATUS':print('HOST',cmd,file=out)
    def wait(prefix,timeout=2,telemetry=False):
        end=time.monotonic()+timeout
        next_poll=time.monotonic()+.01
        while time.monotonic()<end:
            if telemetry and args.telemetry and time.monotonic()>next_poll:
                send('STATUS')
                next_poll=time.monotonic()+1/args.telemetry
            line=dev.readline().decode(errors='replace').strip()
            if not line:continue
            if line.startswith(('IMU ','CORE ','WHEEL ','LOAD ','MODE ','TIMING ','SIG ','SENSE ','RT ','CURRENT','PAD ','HEAP ','STACK ','CPU ','STATUS ','PI ','ADC ','MATH ','TRACE ','CAL ','FAST ','POINT ','BUS ','PHASE ','ENCODER_CONFIG ','END ','INFO ')) or 'Used:' in line or 'Shared:' in line:
                if not telemetry or not line.startswith('STATUS '):print(line,file=out)
            if line.startswith(('Guru','abort(','REJECTED','ESP_ERROR_CHECK','assert failed','E (') ) and 'NimBLE' not in line:
                print(line,file=out)
                if line.startswith(('Guru','abort(','REJECTED','ESP_ERROR_CHECK','assert failed')):raise RuntimeError(line)
            if line.startswith('STATUS ') and line.split()[3]!='0':raise RuntimeError(line)
            if line.startswith(prefix):return line
        raise TimeoutError(prefix)
    try:
        wait('ENCODER_CONFIG 1',5)
        while time.monotonic()-start<30:
            time.sleep(1)
            send('STATUS')
            if wait('STATUS ').startswith('STATUS 1 0 0'):break
        else:raise RuntimeError('not ready')
        time.sleep(.15)
        send('RES')
        wait('Shared interrupts:')
        send('PAD')
        wait('PAD ')
        for cmd in matrix(args.suite):
            if not cmd.strip() or cmd.startswith('#'):continue
            if cmd=='PROFILE':
                send(cmd)
                wait('END profile',5)
                continue
            if cmd.startswith(('MODE ','PI ','IMU ','PHASE ')):
                send(cmd)
                wait(cmd.split()[0]+' ')
                continue
            print(cmd,flush=True)
            send('TIMING START')
            wait('TIMING STARTED')
            send(cmd)
            if cmd.startswith('LOAD '):
                wait('LOAD ',float(cmd.split()[4])/1000+3,True)
            elif cmd.startswith('CURRENT '):
                wait('CURRENT_END',7)
            else:
                wait('END ',10)
            send('TIMING END')
            wait('WHEEL ')
            wait('WHEEL ')
            send('STATUS')
            wait('STATUS ')
        send('PAD')
        wait('PAD ')
    finally:
        send('STOP')
        wait('END stopped')
        send('STATUS')
        wait('STATUS ')
        dev.close()
