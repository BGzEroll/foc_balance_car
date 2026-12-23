"""CPU/Warp check under matched deterministic Iq, including chassis contact."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch

from world import Task,World,gravity,limit_torch


@torch.inference_mode()
def main():
    arg=argparse.ArgumentParser()
    arg.add_argument("out",type=Path)
    a=arg.parse_args()
    torch.set_num_threads(1)
    limit_torch("cuda")
    rows=[]
    for degrees in (13,50,76,100):
        case=Task("rest_contact" if degrees==100 else "parity","recovery",tilt=np.deg2rad(degrees),
                  omega=.55 if degrees!=100 else 0.,duration=2.0)
        a_cpu=World(4,"cpu",86751,hz=100,task=case)
        a_gpu=World(4,"cuda",86751,hz=100,task=case)
        for e in (a_cpu,a_gpu):
            e.sigma.zero_()
        for key in ("q","v","actual","request","last2","est","goal","ring","gravity_ring","wheel_ring","wheel_obs"):
            getattr(a_gpu,key).copy_(getattr(a_cpu,key))
        err_x=[];contacts=[];stops=[];faults=[]
        for k in range(a_cpu.horizon):
            z=.36*np.sin(.084*k)
            inp=torch.full((4,2),float(z))
            states=[]
            for d,u in ((a_cpu,inp),(a_gpu,inp.cuda())):
                _,_,_,failed,_,out=d.controls(u)
                states.append((d.q.clone().cpu().numpy(),out[:,31].cpu().numpy(),
                               failed.cpu().numpy(),out[:,32].cpu().numpy(),gravity(d.q)[:,2].cpu().numpy()))
            err_x.append(np.max(np.abs(states[0][0]-states[1][0])))
            contacts.append([states[0][1],states[1][1]])
            stops.append([states[0][2],states[1][2]])
            faults.append([states[0][3],states[1][3]])
        stop=np.asarray(stops);touch=np.asarray(contacts);broken=np.asarray(faults)
        def issues(array,i):
            values=np.flatnonzero(array[:,i].any(axis=1))
            return float(values[0]*a_cpu.dt) if len(values) else None
        rows.append(dict(degrees=degrees,first_120ms_max_qpos=float(max(err_x[:12])),
                         contact_count_cpu=int(touch[:,0].sum()),contact_count_gpu=int(touch[:,1].sum()),
                         cpu_first_contact_s=issues(touch,0),gpu_first_contact_s=issues(touch,1),
                         cpu_first_terminal_s=issues(stop,0),gpu_first_terminal_s=issues(stop,1),
                         cpu_fault_ticks=int(broken[:,0].sum()),gpu_fault_ticks=int(broken[:,1].sum())))
    a.out.write_text(json.dumps(rows,ensure_ascii=False,indent=2)+"\n")
    print(rows)


if __name__=="__main__":
    main()
