import argparse
import csv
import hashlib
from pathlib import Path
import numpy as np
from hil_client import Client
from car_env import ROOT

p=argparse.ArgumentParser()
p.add_argument("weights",type=Path)
p.add_argument("--endpoint",default="tcp:127.0.0.1:18541")
p.add_argument("--name",default="s3_benchmark")
p.add_argument("--count",type=int,default=12000)
p.add_argument("--inject",action="store_true")
args=p.parse_args()
w=np.load(args.weights)
history=w["w0"].shape[1]//16-1
tag=int(hashlib.sha256(args.weights.read_bytes()).hexdigest()[:8],16)
# Representative bounded fixtures supplemented by complete closed-loop HIL in hil_run.
rng=np.random.default_rng(51271)
current=rng.normal(0,.55,size=(args.count//2+512,16)).astype(np.float32)
current[:,13]+=.45
client=Client(args.endpoint)
rows=[]
try:
    if args.inject:
        actual=client.write
        client.write=lambda _:None
        def drop_once(payload):
            client.write=actual
        client.write=drop_once
        assert client.call([0]*16,0)[3]==tag
        a=client.call([.05]*16)[0]
        client.sequence-=1
        b=client.call([.05]*16)[0]
        assert a==b and client.retries>=1
        print("Dropped request recovered and duplicate did not advance actor history",flush=True)
    for kernel in (1,2):
        if client.call([0]*16,0)[3]!=tag:raise RuntimeError("Unrecognized MCU model")
        queue=[]
        for i,d in enumerate(current):
            a,cycles,mhz,_,wall=client.call(d,kernel)
            queue.append(d)
            x=np.concatenate([queue[i-3*j] if i>=3*j else np.zeros(16,np.float32)
                              for j in range(history+1)])
            for j in range(3):
                x=w[f"w{j}"]@x+w[f"b{j}"]
                if j<2:x=np.maximum(0,x)
            err=np.max(np.abs(np.array(a)-np.tanh(x)))
            assert err<4e-4,(i,err)
            if i>=512:rows.append([kernel,i,cycles,mhz,cycles/mhz,wall,err])
finally:
    client.close()
    (ROOT/"runs").mkdir(exist_ok=True)
    with (ROOT/"runs"/(args.name+".csv")).open("w",newline="") as f:
        wr=csv.writer(f)
        wr.writerow(["kernel","tick","cycles","mhz","inference_us","roundtrip_us","max_action_error"])
        wr.writerows(rows)
    print(len(rows),"timed rows,",client.retries,"retries")
