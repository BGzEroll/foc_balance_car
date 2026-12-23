"""Measure on-device environment/control throughput at representative batch sizes."""
import argparse
import csv
from pathlib import Path
import time

import torch
from models import Actor
from world import World,limit_torch


@torch.inference_mode()
def main():
    p=argparse.ArgumentParser()
    p.add_argument("checkpoint",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--sizes",nargs="+",type=int,default=(256,768,1536))
    p.add_argument("--ticks",type=int,default=700)
    p.add_argument("--device",default="cuda")
    a=p.parse_args()
    torch.set_num_threads(1)
    dev=a.device
    limit_torch(dev)
    cfg=torch.load(a.checkpoint,map_location=dev,weights_only=False)
    c=cfg["config"];nobs=19*(1+c["history"])
    actor=Actor(nobs,c["width"],c.get("kind","mlp"),c["std"],"target" in cfg,c.get("symmetric",False),
                c.get("logstd_max",.05),c.get("identify",False)).to(dev)
    actor.load_state_dict(cfg["actor"])
    rows=[]
    for n in a.sizes:
        env=World(n,dev,69120,hz=c["hz"],history=c["history"],level=1)
        h=actor.state(n,dev)
        x,p=env.observe3(True)
        for i in range(a.ticks+100):
            if i==100:
                if dev=="cuda":
                    torch.cuda.synchronize();torch.cuda.reset_peak_memory_stats()
                start=time.perf_counter()
            mu,_,h=actor(x,h)
            x,p,_,f,to,record=env.controls(mu.tanh())
            done=f|to
            env.reset(done);env.commands(done);x,p=env.observe3()
            h=h*(~done)[:,None]
        if dev=="cuda":
            torch.cuda.synchronize()
        period=time.perf_counter()-start
        rows.append(dict(worlds=n,hz=c["hz"],ticks=a.ticks,seconds=period,
            env_steps_per_s=n*a.ticks/period,physics_steps_per_s=env.m*n*a.ticks/period,
            peak_torch_reserved_mib=torch.cuda.max_memory_reserved()/2**20 if dev=="cuda" else 0,
            backend_faults=int(env.backend_fault_count)))
    with a.output.open("w",newline="") as f:
        w=csv.DictWriter(f,list(rows[0]));w.writeheader();w.writerows(rows)
    print(rows)


if __name__=="__main__":
    main()
