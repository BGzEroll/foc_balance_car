"""Physical ESP32-S3 policies drive the CPU MuJoCo lockstep. Host net is a witness."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
import torch as t
from hil_client import Client
from evaluate import load_actor,metrics
from car_env import Car,CASES,ROOT

@t.no_grad()
def run(args):
    t.set_num_threads(1)
    tag=int(hashlib.sha256(args.model.read_bytes()).hexdigest()[:8],16)
    w=np.load(args.model)["w0"]
    history=w.shape[1]//16-1
    client=Client(args.endpoint)
    runs=ROOT/"runs";runs.mkdir(exist_ok=True)
    summary=[];timing=[];series={}
    stride=max(1,round(.015/args.dt))
    try:
        for case in args.cases:
            t.manual_seed(496721+case)
            env=Car(1,"cpu",args.dt,history,True,case)
            f=load_actor(args.model,env)
            obs,_=env.observe(True)
            answer=client.call([0]*16,0,stride)
            if answer[3]!=tag: raise RuntimeError(f"Unexpected actor tag {answer[3]:08x}, expected {tag:08x}")
            rows=[]
            for tick in range(round(args.seconds/args.dt)):
                raw=obs[0,:16].numpy()
                actual,cycles,mhz,tag_seen,rtt=client.call(raw,args.kernel,stride)
                pc=f(obs)[0].numpy()
                error=float(np.max(np.abs(np.asarray(actual)-pc)))
                if error>3e-4:
                    raise RuntimeError(f"FP32/observation divergence at {case=} {tick=} {error=:.6g}")
                action=t.tensor([actual],dtype=t.float32)
                _,fail,_,obs,_,r=env.step(action)
                timing.append(dict(case=CASES[case],tick=tick,cycles=cycles,cpu_mhz=mhz,
                                   inference_us=cycles/mhz,roundtrip_us=rtt,max_action_error=error))
                rows.append(r[0].numpy().copy())
                if fail.item():break
            z=np.array(rows)
            value=metrics(z,args.dt)
            value.update(method=args.name,case=CASES[case],repeat=0,dt=args.dt)
            summary.append(value)
            series[str(case)]=z[None]
            print(args.name,CASES[case],value["survived"],value["seconds"], client.retries,flush=True)
    finally:
        client.close()
        for list_,suffix in ((summary,""),(timing,"_timing")):
            if list_:
                with (runs/f"{args.name}{suffix}.csv").open("w",newline="") as f:
                    writer=csv.DictWriter(f,fieldnames=list(list_[0]))
                    writer.writeheader();writer.writerows(list_)
        np.savez_compressed(runs/f"{args.name}.npz",dt=args.dt,**series)
        (runs/f"{args.name}.json").write_text(json.dumps(dict(**vars(args),history=history,
                      serial_retries=client.retries),default=str,indent=2))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--endpoint",default="tcp:127.0.0.1:18541")
    p.add_argument("--model",type=Path,required=True)
    p.add_argument("--name",default="S3_HIL")
    p.add_argument("--dt",type=float,default=.005)
    p.add_argument("--seconds",type=float,default=8.)
    p.add_argument("--cases",type=int,nargs="+",default=[0,1,3,6,7,8,11,14])
    p.add_argument("--kernel",type=int,choices=(1,2),default=2)
    run(p.parse_args())
