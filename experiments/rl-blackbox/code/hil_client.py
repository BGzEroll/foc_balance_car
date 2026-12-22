import socket
import struct
import time
import zlib

IN_MAGIC=0x42524c31
OUT_MAGIC=0x42524f31
OUT_LENGTH=40
OUT_HEADER=struct.pack("<I",OUT_MAGIC)

class Client:
    def __init__(self,path,baud=460800,serial_obj=None):
        if serial_obj is not None:
            self.write=serial_obj.write
            self.read=serial_obj.read
            self.close=serial_obj.close
        elif path.startswith("tcp:"):
            host,port=path[4:].rsplit(":",1)
            self.tcp=socket.create_connection((host,int(port)),timeout=.75)
            self.write=self.tcp.sendall
            self.read=self.tcp.recv
            self.close=self.tcp.close
        else:
            from serial import Serial
            serial=Serial(None,baud,timeout=.10)
            serial.dtr=False
            serial.rts=False
            serial.port=path
            serial.open()
            serial.reset_input_buffer()
            self.write=serial.write
            self.read=serial.read
            self.close=serial.close
        self.sequence=0
        self.buffer=b""
        self.retries=0

    def call(self,obs,mode=1,stride=3):
        self.sequence+=1
        start=time.perf_counter_ns()
        frame=struct.pack("<4I16f",IN_MAGIC,self.sequence,mode,stride,*obs)
        frame+=struct.pack("<I",zlib.crc32(frame))
        for attempt in range(3):
            self.write(frame)
            deadline=time.monotonic()+.26
            while time.monotonic()<deadline:
                mark=self.buffer.find(OUT_HEADER)
                if mark<0:
                    self.buffer=self.buffer[-3:]
                elif len(self.buffer)-mark>=OUT_LENGTH:
                    response=self.buffer[mark:mark+OUT_LENGTH]
                    self.buffer=self.buffer[mark+OUT_LENGTH:]
                    _,seq,cycles,mhz,tag,echo,err,l,r,crc=struct.unpack("<7I2fI",response)
                    if zlib.crc32(response[:-4])!=crc or seq!=self.sequence:
                        continue
                    if err or echo!=stride:raise RuntimeError(f"MCU reply {err=} {echo=}")
                    return (l,r),cycles,mhz,tag,(time.perf_counter_ns()-start)/1000
                try:self.buffer+=self.read(max(1,OUT_LENGTH-len(self.buffer)))
                except TimeoutError:break
            self.retries+=1
        raise TimeoutError(f"No valid MCU response for sequence {self.sequence}")

if __name__=="__main__":
    import sys
    c=Client(sys.argv[1])
    try:
        print(c.call([0]*16,0))
        print(c.call([0]*16))
    finally:c.close()
