"""Fit small pure-Actor students on policy and student-generated observations."""
import argparse
from pathlib import Path
import csv
import numpy as np
import torch as t
from ppo import Net,create,save,ROOT

p=argparse.ArgumentParser()
p.add_argument("teacher",type=Path);p.add_argument("--device",default="cuda")
a=p.parse_args()
st=t.load(a.teacher,weights_only=False,map_location=a.device)
cfg=argparse.Namespace(**st["args"]);cfg.device=a.device
t.manual_seed(2819)
e=create(cfg,512)
e.progress=.92
teacher=Net(e.dims,e.critic_dims,cfg.width,cfg.std,getattr(cfg,"arch","mlp")).to(a.device)
teacher.load_state_dict(st["params"])
students=[Net(16,26,w,.10).to(a.device) for w in (32,64)]
optim=[t.optim.Adam(m.actor.parameters(),lr=.00085,fused=a.device=="cuda") for m in students]
xx=[];yy=[]
ob,_=e.observe(True)
for phase in range(4):
    with t.no_grad():
        for i in range(750):
            teach=teacher.actor(ob).tanh()
            pupil=students[phase%2].actor(ob[:,:16]).tanh()
            mixture=t.where(e.rand(e.n,1)<[0.,.23,.52,.68][phase],pupil,teach)
            if i%4==0:
                xx.append(ob[:,:16].clone());yy.append(teach.clone())
            _,f,to,_,_,_=e.step(mixture)
            e.reset(f|to);e.commands(f|to);ob,_=e.observe()
    x=t.cat(xx);y=t.cat(yy)
    for m,o,width in zip(students,optim,(32,64)):
        for epoch in range(7):
            losses=[]
            for part in t.randperm(len(x),device=a.device).split(3072):
                loss=(m.actor(x[part]).tanh()-y[part]).square().mean()
                o.zero_grad();loss.backward();o.step()
                losses.append(float(loss))
        name=f"student{width}"
        dest=ROOT/"models"/name
        dest.mkdir(exist_ok=True,parents=True)
        with (dest/"distill.csv").open("a",newline="") as file:
            csv.writer(file).writerow([phase,len(x),np.mean(losses)])
        model_args=argparse.Namespace(**vars(cfg))
        model_args.history=0;model_args.width=width;model_args.arch="mlp";model_args.name=name
        if phase==3:save(dest/"best.pt",m,o,len(x),0,model_args)
        print(phase,name,len(x),np.mean(losses),flush=True)
