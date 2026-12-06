"""Interactive UART capture; no automatic motion or stop on exit. Center before STOP."""
import csv, os, pathlib, select, sys, time, json
import serial
root=pathlib.Path(__file__).resolve().parent
s=serial.Serial(port=None,baudrate=115200,timeout=0,exclusive=True);s.dtr=s.rts=False
s.port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A33014245-if00';s.open()
log=(root/(sys.argv[1]+'.log')).open('a',buffering=1); buf=b'';capture=None;dob_capture=None
imu_poll=False;next_imu=0
dmp_capture=None
queue=[]
def begin_next():
 global capture
 item=queue.pop(0)
 if capture:capture.close()
 capture=(root/(item['name']+'.csv')).open('w',buffering=1)
 cmd=item['command'];print('LOGGING '+item['name'],flush=True)
 log.write(f'{time.time():.6f} HOST {cmd}\n');s.write((cmd+'\n').encode());s.flush()
try:
 while True:
  rd,_,_=select.select([s,sys.stdin],[],[],.005 if imu_poll else 1)
  if imu_poll and time.monotonic()>=next_imu:
   s.write(b'DMP\n');next_imu=time.monotonic()+.025
  if sys.stdin in rd:
   cmd=sys.stdin.readline().strip()
   if cmd=='QUIT':break
   if cmd.startswith('IMU '):imu_poll=cmd=='IMU ON';continue
   if cmd.startswith('BATCH '):
    queue=json.loads((root/cmd[6:]).read_text());begin_next();continue
   if cmd=='PAUSE':queue=[];print('QUEUE PAUSED; current test continues',flush=True);continue
   if cmd=='CANCEL':queue=[];cmd='HOLD'
   if cmd.startswith('LOG '):
    if capture: capture.close()
    capture=(root/(cmd[4:]+'.csv')).open('w',buffering=1);print('LOGGING '+cmd[4:],flush=True);continue
   log.write(f'{time.time():.6f} HOST {cmd}\n');s.write((cmd+'\n').encode());s.flush()
  if s in rd:
   buf+=s.read(s.in_waiting or 1)
   while b'\n' in buf:
    line,buf=buf.split(b'\n',1);line=line.decode(errors='replace').strip()
    if not line:continue
    stamp=time.time();log.write(f'{stamp:.6f} {line}\n')
    if line=='TEST_END complete_holding' and queue:begin_next()
    elif line.startswith('TEST_END ') and line!='TEST_END complete_holding':queue=[]
    if line.startswith('DATA_HEADER ') and capture:capture.write('host_s,'+line[12:]+'\n')
    elif line.startswith('DATA ') and capture:capture.write(f'{stamp:.6f},'+line[5:]+'\n')
    elif line=='DMP_BEGIN':
     name=pathlib.Path(capture.name).stem if capture else 'passive'
     dmp_capture=(root/(name+'-imu.csv')).open('w',buffering=1);print(line,flush=True)
    elif line.startswith('DMP_HEADER '):
     if dmp_capture:dmp_capture.write(line[11:]+'\n')
    elif line.startswith('DMP_DATA '):
     if dmp_capture:dmp_capture.write(line[9:]+'\n')
    elif line=='DMP_END':
     if dmp_capture:dmp_capture.close();dmp_capture=None
     print(line,flush=True)
    elif line.startswith('DOB_BEGIN '):
     if dob_capture:dob_capture.close()
     name=pathlib.Path(capture.name).stem if capture else 'passive'
     dob_capture=(root/(name+'-dob.csv')).open('w',buffering=1);print(line,flush=True)
    elif line.startswith('DOB_DATA '):
     if dob_capture:dob_capture.write(line[9:]+'\n')
    elif line.startswith('DOB_HEADER '):
     if dob_capture:dob_capture.write(line[11:]+'\n')
    elif line=='DOB_END':
     if dob_capture:dob_capture.close();dob_capture=None
     print(line,flush=True)
    elif not line.startswith(('DATA ','LIFT ','DMP ')):print(line,flush=True)
finally:
 if dmp_capture:dmp_capture.close()
 if dob_capture:dob_capture.close()
 if capture:capture.close()
 s.close();log.close()
