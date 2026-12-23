"""Sequence DAgger. The recurrent learner receives only the deployed observation."""
import argparse,csv
from pathlib import Path
import torch as t
from train import Policy
from plant import StageCar,ROOT
from direct_teacher import DirectTeacher

p=argparse.ArgumentParser()
p.add_argument("--seed",type=int,default=616)
p.add_argument("--name",default="gru_direct_init")
a=p.parse_args()
t.manual_seed(a.seed)
e=StageCar(448,"cuda",randomize=True)
n=e.n; width=96; length=32; H=96
net=Policy(16,e.critic_dims,width,"gru",.07).cuda()
expert=DirectTeacher(e)
expert.reset(t.ones(n,dtype=t.bool,device="cuda"))
o=t.optim.Adam(net.actor.parameters(),lr=.0005,fused=True)
# Memory parameters are part of the actor even though stored outside the decoder.
o.add_param_group({"params":net.memory.parameters()})
st=net.state(n,"cuda");obs,_=e.observe(True)
e.responsive=True
path=ROOT/"models"/a.name;path.mkdir(parents=True,exist_ok=True)
for block in range(36):
    phase=block//9
    e.motion_stage=(.13,.27,.39,.48)[phase]
    ob=t.empty(H,n,16,device="cuda")
    h=t.empty(H,n,width,device="cuda")
    y=t.empty(H,n,2,device="cuda")
    mask=t.zeros(H,n,dtype=t.bool,device="cuda")
    with t.no_grad():
        for j in range(H):
            ob[j]=obs;h[j]=st
            mu,st=net.step(obs,st)
            teach=expert.policy();y[j]=teach
            use=e.rand(n,1)<[0.,.20,.45,.63][phase]
            _,failed,timeout,_,_,_=e.step(t.where(use,mu.tanh(),teach))
            mask[j]=failed|timeout
            st=st*(~mask[j])[:,None]
            e.reset(mask[j]);expert.reset(mask[j]);e.commands(mask[j]);obs,_=e.observe()
    errors=[]
    for _ in range(3):
        for q in t.randperm((H//length)*n,device="cuda").split(160):
            lane=q%n
            beg=(q//n)*length
            rows=beg[None]+t.arange(length,device="cuda")[:,None]
            output,_=net.sequence(ob[rows,lane],h[beg,lane],mask[rows,lane])
            loss=((output.tanh()-y[rows,lane]).square()*(1.+.55*ob[rows,lane,11:13].abs().mean(2,keepdim=True))).mean()
            o.zero_grad(set_to_none=True);loss.backward();t.nn.utils.clip_grad_norm_(net.parameters(),1.);o.step()
            errors.append(loss.detach())
    mse=float(t.stack(errors).mean())
    with (path/"imitation.csv").open("a",newline="") as f:csv.writer(f).writerow([block,(block+1)*H*n,mse])
    if block%6==0 or block==35:print(a.name,block,mse,int(e.backend_fault_count),flush=True)
cfg=dict(name=a.name,width=width,arch="gru",history=0,std=.065,seed=a.seed,device="cuda")
t.save(dict(model=net.state_dict(),args=cfg,steps=0),path/"imitation.pt")
