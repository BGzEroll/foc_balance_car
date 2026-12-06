"""Capture bounded DOB traces on the user-confirmed stand, with balance disabled."""
import csv,pathlib,sys,time
import serial
root=pathlib.Path(__file__).resolve().parent
prefix=sys.argv[1] if len(sys.argv)>1 else 'original'
plan=[('l-static',0,0,0),('r-static',1,0,0),('l-pulse12',0,1,.12),('r-pulse12',1,1,.12),
      ('l-pulse20',0,1,.20),('r-pulse20',1,1,.20),('l-multi20',0,2,.20),('r-multi20',1,2,.20)]
if prefix=='tones':
 plan=[('l-tone25a',0,3,.20),('r-tone25a',1,3,.20),('l-tone40a',0,4,.30),('r-tone40a',1,4,.30),
       ('l-tone25b',0,3,-.30),('r-tone25b',1,3,-.30),('l-tone40b',0,4,-.30),('r-tone40b',1,4,-.30)]
if prefix in ('strongtones','checkedtones'):
 plan=[('l-tone25',0,3,.60),('r-tone25',1,3,.60),('l-tone40',0,4,.60),('r-tone40',1,4,.60)]
s=serial.Serial(port=None,baudrate=115200,timeout=.2,exclusive=True);s.dtr=s.rts=False
s.port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A33014245-if00';s.open()
log=(root/(prefix+'-uart.log')).open('a',buffering=1)
def send(cmd):
 log.write(f'{time.time():.6f} HOST {cmd}\n');s.write((cmd+'\n').encode());s.flush()
def line():
 v=s.readline().decode(errors='replace').strip()
 if v:log.write(f'{time.time():.6f} {v}\n')
 if v.startswith('ENCODER_CONFIG ') and not v.endswith('0x0300'):raise RuntimeError(v)
 return v
def status():
 send('STATUS');deadline=time.monotonic()+3
 while time.monotonic()<deadline:
  v=line()
  if v.startswith('STATUS '):return v.split()
 raise TimeoutError('STATUS')
try:
 deadline=time.monotonic()+45
 while True:
  st=status()
  if st[2]!='0' or st[3]!='0':raise RuntimeError(st)
  if st[1]=='1':break
  if time.monotonic()>deadline:raise TimeoutError('calibration')
  time.sleep(1)
 for name,motor,kind,amp in plan:
  name=prefix+'-'+name;send(f'DOB {motor} {kind} {amp}');rows=[];n=None;deadline=time.monotonic()+40
  while time.monotonic()<deadline:
   v=line()
   if v.startswith('DOB_BEGIN '):n=int(v.split()[-1])
   elif v.startswith('DOB_DATA '):rows.append(v[9:])
   elif v=='REJECTED' or 'task_wdt' in v or 'Guru Meditation' in v:raise RuntimeError(v)
   elif v=='DOB_END':break
  else:raise TimeoutError(name)
  assert n==len(rows) and n>500,(name,n,len(rows))
  (root/(name+'.csv')).write_text('us,angle,iq,speed,disturbance\n'+'\n'.join(rows)+'\n')
  st=status();print(name,'samples',n,'duration_us',rows[-1].split(',')[0],'status',st[1:4],flush=True)
  if st[2]!='0' or st[3]!='0':raise RuntimeError(st)
  time.sleep(.5)
finally:
 s.close();log.close()
