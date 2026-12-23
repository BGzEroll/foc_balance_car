"""Behavior cloning / DAgger from the historical LQI approximation, used only to initialize PPO."""
import argparse
import csv
import numpy as np
import torch as t
from plant import ROOT,StageCar
from train import Policy
from teacher import Teacher

p=argparse.ArgumentParser()
p.add_argument("--name",default="expert_init")
p.add_argument("--teacher",choices=("legacy","direct"),default="legacy")
args=p.parse_args()
t.manual_seed(2918)
t.set_num_threads(2)
env=StageCar(448,"cuda",history=3,randomize=True)
if args.teacher=="direct":
    from direct_teacher import DirectTeacher
    expert=DirectTeacher(env)
    env.responsive=True
else:
    expert=Teacher(env)
net=Policy(env.dims,env.critic_dims,192,"mlp",.09).cuda()
opt=t.optim.Adam(net.actor.parameters(),lr=.0009,fused=True)
preds=[];refs=[]
dest=ROOT/"models"/args.name
dest.mkdir(parents=True,exist_ok=True)
expert.reset(t.ones(env.n,dtype=t.bool,device="cuda"))
ob,_=env.observe(True)
for phase,mix in enumerate((0.,.25,.48,.70)):
    env.motion_stage=(.12,.28,.38,.45)[phase]
    with t.no_grad():
        for i in range(1100):
            action=expert.policy()
            own=net.actor(ob).tanh()
            if i%4==0:
                preds.append(ob.clone());refs.append(action.clone())
            select=env.rand(env.n,1)<mix
            _,f,to,_,_,_=env.step(t.where(select,own,action))
            env.reset(f|to);expert.reset(f|to);env.commands(f|to);ob,_=env.observe()
    x,y=t.cat(preds),t.cat(refs)
    for epoch in range(8):
        errors=[]
        for ids in t.randperm(len(x),device="cuda").split(4096):
            # Moving intervals still contribute to the supervised fit at raw duty changes.
            loss=((net.actor(x[ids]).tanh()-y[ids]).square()*(1.+.50*x[ids,11:13].abs().mean(1,keepdim=True))).mean()
            opt.zero_grad(set_to_none=True);loss.backward();opt.step()
            if epoch==7:errors.append(loss.detach())
    mse=float(t.stack(errors).mean())
    print(phase,len(x),mse,int(env.backend_fault_count),flush=True)
    with (dest/"imitation.csv").open("a",newline="") as f:csv.writer(f).writerow([phase,len(x),mse])
    np.savez(dest/"init.npz",**{f"{name}{i}":getattr(l,attr).detach().cpu().numpy()
                                for i,l in enumerate(net.actor[::2])
                                for name,attr in (("w","weight"),("b","bias"))})
