"""Run a noncausal linear-preview + state-correction reference in the nonlinear plant."""
import csv
import numpy as np
import torch as t
from preview import plan
from plant import StageCar,ROOT
from tasks import SWEEP,TEST
from metrics import score

t.set_num_threads(1)
# Use the frozen names for high-dynamics cases included in the main protocol.
cases=[a for a in TEST if a.name in ("reverse","rapid_reverse","hard_step")]
cases.extend(a for a in SWEEP if a.amplitude in (.30,.62) and abs(a.period-4.)>.1)
rows=[]; traces={}
for task in cases:
    seed=628011+TEST.index(task) if task in TEST else 853102+SWEEP.index(task)
    t.manual_seed(seed)
    e=StageCar(4,"cpu",task=task)
    cmd,x,status=plan(task)
    if x is None:continue
    y=t.as_tensor(x,dtype=t.float32)
    corr=t.tensor([-15.,-14.,-20.,-2.05])
    data=[]
    for j in range(e.horizon):
        p,r,heading=e.angle()
        plant=t.column_stack((e.q[:,0],e.v[:,0],p,e.v[:,4]))
        collective=(y[j+1,4]-(plant-y[j,:4])@corr).clamp(-8,8)
        yaw=(-3.7*heading-1.25*e.v[:,5]).clamp(-8+collective.abs(),8-collective.abs())
        _,failed,_,_,_,rec=e.step(t.column_stack((collective-yaw,collective+yaw))/8)
        data.append(rec.clone())
        e.reset(failed);e.commands(failed)
    raw=t.stack(data).transpose(0,1).numpy()
    for repeat,tr in enumerate(raw):
        f=np.flatnonzero(tr[:,12]>.5)
        if len(f):tr[f[0]+1:]=np.nan
        rows.append(dict(method="preview_physical",split="reference",case=task.name,kind=task.kind,tier=task.tier,
                         repeats=repeat,seed=seed,**score(tr,task,.005)))
    traces[task.name]=raw
    print(task.name,status,sum(r["passed"] for r in rows[-4:]),flush=True)
with (ROOT/"runs/preview_physical.csv").open("w",newline="") as f:
    w=csv.DictWriter(f,rows[0]);w.writeheader();w.writerows(rows)
np.savez_compressed(ROOT/"runs/preview_physical.npz",dt=.005,**traces)
