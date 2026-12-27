"""固件内定时，串口只下发整段参数并在停激励后取数。"""
from pathlib import Path
import argparse,hashlib,time,sys,zlib,json
import serial
from serial.tools.list_ports import comports
import numpy as np
frame=np.dtype([(k,'<u4') for k in 'us seq'.split()]+[(k,'<u2') for k in 'raw age a b bus phase da db'.split()]+[(k,'<i2') for k in 'req dist comp ref iq id vd vq'.split()]+[('speed','<f4')])
encoder=np.dtype([('us','<u4'),('raw','<u2'),('age','<u2'),('iq','<f4'),('speed','<f4'),('dist','<f4')])
root=Path(__file__).parent/'data'
def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()

class Board:
    def __init__(self,args):
        port=args.port
        if not port:
            port,=[p.device for p in comports() if p.vid==0x1a86 and p.pid==0x55d3]
        self.s=serial.Serial(None,args.baud,timeout=.2,exclusive=True)
        self.s.dtr=self.s.rts=False
        self.s.port=port
        self.s.open()
        self.out=root/args.batch
        self.out.mkdir(exist_ok=True)
        self.build=args.build
        self.elf=sha(self.build/'balance_car.elf')
        self.bin=sha(self.build/'balance_car.bin')
        self.log=(self.out/'log.txt').open('a',buffering=1)
        self.cfg=''
        self.text=[]
        self.blobs=[]
        self.id=''
    def send(self,line):
        self.s.write((line+'\n').encode())
        print('> '+line,file=self.log)
    def wait(self,prefix,timeout=3):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            line=self.s.readline().decode(errors='replace').strip()
            if not line:continue
            if line.startswith('BLOB '):
                _,size,crc=line.split()
                self.s.timeout=3
                block=self.s.read(int(size))
                self.s.timeout=.2
                if len(block)!=int(size) or zlib.crc32(block)!=int(crc,16):
                    raise ValueError((line,len(block),hex(zlib.crc32(block))))
                self.blobs.append(block)
            if line.startswith(('STATUS ','WHEEL ','CORE ','PHASE ','RT ','TRACE ','SENSE ','TIMING ','SIG ','DOB ','LOAD ','CAP ','IDENT ','OUTPUT ','HEAP ','STACK ','ENCODER_CONFIG ','END ','BLOB ','PHSTAT ','STATE ','CONTROL ','ADC ','CHAIN ','FAST ','CURRENT','CPU ','COST ','DIAG ','EPOCH ','EVAL ','SAT ','GAIN ')):
                print(line,file=self.log)
                self.text.append(line)
            if line.startswith(('abort(','assert failed','Guru','REJECTED','ALLOC_FAIL','ESP_ERROR_CHECK','LOAD oom')):raise RuntimeError(line)
            if line.startswith(prefix):return line
        raise TimeoutError(prefix)
    def status(self):
        self.send('STATUS')
        l=self.wait('STATUS ')
        if l.split()[3]!='0':raise RuntimeError(l)
        return l.startswith('STATUS 1 0 0')
    def boot(self):
        self.s.rts=True
        time.sleep(.14)
        self.s.rts=False
        print('BOOT',self.bin,file=self.log)
        self.wait('ENCODER_CONFIG 1',5)
        for _ in range(30):
            time.sleep(.8)
            if self.status():break
        else:raise RuntimeError('not ready')
        time.sleep(.1)
        self.send('IDENT')
        self.id=self.wait('IDENT LAB1 ')
        print(self.id,flush=True)
        if self.elf not in self.id: raise RuntimeError('unexpected ELF')
    def trial(self,row):
        if not row.strip() or row.startswith('#'):return
        if row.startswith('DOB '):
            self.send(row)
            self.cfg=self.wait('DOB ')
            time.sleep(.12)
            return
        label,cmd=row.split(' ',1)
        path=self.out/(label+'.npz')
        if path.exists():return
        self.text=[]
        self.blobs=[]
        print(label,cmd,flush=True)
        self.send('TIMING START')
        self.wait('TIMING STARTED')
        self.send(cmd)
        wave=int(cmd.split()[1]) if cmd.startswith('LAB ') else 0
        if cmd.startswith('LAB '):
            self.wait('LOAD ',float(cmd.split()[5])/1000+8)
        elif cmd.startswith('CURRENT '):self.wait('CURRENT_END',8)
        else:self.wait('END ',10)
        self.send('TIMING END')
        self.wait('WHEEL ')
        self.wait('WHEEL ')
        self.status()
        if cmd.startswith("LAB ") and int(cmd.split()[6]):
            for attempt in range(4):
                self.blobs=[]
                self.send("FETCH")
                try:
                    self.wait('FETCHED',5)
                    break
                except (TimeoutError,ValueError) as e:
                    print('retry',e,flush=True)
                    time.sleep(1)
                    self.s.reset_input_buffer()
            else:raise IOError("capture lost")
        caps=[t.split() for t in self.text if t.startswith('CAP ')]
        arrays={}
        if caps:
            cap=caps[0]
            print('frames',cap[6:8],flush=True)
            if int(cap[2])==1:
                for i in range(2):
                    arrays['lr'[i]]=np.frombuffer(self.blobs[i],frame)
                    assert len(arrays['lr'[i]])==int(cap[6+i])
            else:arrays['e']=np.frombuffer(self.blobs[0],encoder)
        np.savez_compressed(path,meta=json.dumps(dict(ident=self.id,bin=self.bin,cmd=cmd,dob=self.cfg,log=self.text)),**arrays)
    def run(self,path):
        for row in path.read_text().splitlines():self.trial(row)
    def close(self):
        self.send('STOP')
        self.wait('END stopped')
        self.send('ABORT')
        self.wait('END aborted')
        self.send('OUTPUT')
        print(self.wait('OUTPUT '),flush=True)
        self.s.close()

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('batch')
    parser.add_argument('build',type=Path)
    parser.add_argument('jobs',type=Path)
    parser.add_argument('--port')
    parser.add_argument('--baud',type=int,default=1500000)
    args=parser.parse_args()
    b=Board(args)
    try:
        b.boot()
        if args.jobs.is_dir():
            while not (args.jobs/'quit').exists():
                for path in sorted(args.jobs.glob('*.job')):
                    b.run(path)
                    path.rename(path.with_suffix('.done'))
                time.sleep(.2)
        else:b.run(args.jobs)
    finally:b.close()
