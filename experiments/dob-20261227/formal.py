"""仅测正式固件启动、时钟及停机；只有临时导出树的最小调用方认识 NATIVE。"""
from bench import Board
from pathlib import Path
from argparse import ArgumentParser
import time

def verify(b,caller):
    b.s.rts=True
    time.sleep(.15)
    b.s.rts=False
    print('BOOT',b.bin,b.elf,file=b.log)
    b.wait('ENCODER_CONFIG 1',5)
    time.sleep(.45)
    b.send('OUTPUT')
    assert 'forced_low=1' in b.wait('OUTPUT ')
    b.sync()
    for _ in range(32):
        time.sleep(.8)
        if b.status():break
    else:raise RuntimeError('init timed out')
    b.send('RES')
    b.wait('Shared interrupts:')
    b.send('PAD')
    b.wait('PAD ')
    b.sync()
    if caller:
        for hz,left,right,f in [(200,.18,0,5),(200,0,-.18,5),(200,.22,.22,6),(200,-.23,.14,6),(100,.16,-.22,3),(250,.12,.18,8),(500,.08,-.08,40)]:
            b.send(f'NATIVE {hz} {left} {right} {f}')
            msg=b.wait('NATIVE ',4)
            print(msg,flush=True)
            assert int(msg.split()[5])==2*hz
            b.wait('END native')
            assert b.status()
        b.send('NATIVE LOSS')
        print(b.wait('LOSS '),flush=True)
    else:
        if b.out.name=='direct':
            b.send('STATE')
            b.wait('STATE ')
        time.sleep(2)
        b.send('STOP')
        b.wait('END stopped')
        time.sleep(.2)
        assert b.status()
    b.sync()
if __name__=='__main__':
    p=ArgumentParser()
    p.add_argument('batch',choices=['default','direct','caller'])
    p.add_argument('build',type=Path)
    p.add_argument('--port')
    p.set_defaults(baud=115200,resets=0)
    args=p.parse_args()
    b=Board(args)
    try:verify(b,args.batch=='caller')
    finally:b.close()
