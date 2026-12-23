import json
import torch as t
from dataclasses import replace
from plant import StageCar,ROOT
from tasks import Task

t.set_num_threads(1)
events=[]
for tilt in (.08,.55,.92):
    task=Task("audit","recovery",tilt=tilt,omega=0.,duration=2)
    a=StageCar(3,"cpu",task=task)
    b=StageCar(3,"cuda",task=task)
    b.q[:]=a.q.cuda()
    b.v[:]=a.v.cuda()
    b.est[:]=a.est.cuda()
    t.cuda.synchronize()
    delta=[];contact=[0,0];first=[None,None];worst=[0.,0.]
    for k in range(320):
        x=.04 if 4<k<11 else 0.
        _,f,_,_,_,r=a.step(t.full((3,2),x))
        _,g,_,_,_,s=b.step(t.full((3,2),x,device="cuda"))
        s=s.cpu()
        if k<25: delta.append(float((r[:,14:23]-s[:,14:23]).abs().max()))
        for i,(done,d) in enumerate(((f,r),(g.cpu(),s))):
            contact[i]+=int(d[:,31].sum())
            if done.any() and first[i] is None:first[i]=(k+1)*a.dt
            worst[i]=max(worst[i],float(d[:,4:6].abs().max()))
    events.append(dict(initial_tilt=tilt,qpos_maxdiff_first_125ms=max(delta),
                       body_contact_cpu_gpu=contact,first_failure_cpu_gpu=first,
                       max_angle_cpu_gpu=worst,backend_faults_gpu=int(b.backend_fault_count)))
    print(events[-1],flush=True)
(ROOT/"runs"/"plant_parity.json").write_text(json.dumps(events,indent=2))
