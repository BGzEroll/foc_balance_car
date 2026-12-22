import argparse
import csv
import math
import time
import json
from pathlib import Path

import numpy as np
import torch as t
from torch import nn
from torch.nn import functional as F

from car_env import ROOT,Car

class RecurrentActor(nn.Module):
    def __init__(self,n,w):
        super().__init__()
        self.gru=nn.GRU(16,w,batch_first=True)
        self.head=nn.Sequential(nn.Linear(w,w),nn.Tanh(),nn.Linear(w,2))
        self.head[-1].weight.data.mul_(.02)
        self.head[-1].bias.data.zero_()
    def forward(self,ob):
        z=ob.reshape(-1,ob.shape[-1]//16,16).flip(1)
        _,h=self.gru(z)
        return self.head(h[-1])

class AdaptiveActor(nn.Module):
    def __init__(self,n,w):
        super().__init__()
        self.estimator=nn.Sequential(nn.Linear(n,w),nn.ReLU(),nn.Linear(w,4))
        self.head=nn.Sequential(nn.Linear(20,w),nn.ReLU(),nn.Linear(w,w),nn.ReLU(),nn.Linear(w,2))
        self.head[-1].weight.data.mul_(.02)
        self.head[-1].bias.data.zero_()
    def estimate(self,ob):
        return self.estimator(ob)
    def forward(self,ob):
        return self.head(t.cat((ob[:,:16],self.estimate(ob)),dim=-1))

class Net(nn.Module):
    def __init__(self,n,nv,w,std,arch="mlp"):
        super().__init__()
        self.actor=nn.Sequential(nn.Linear(n,w),nn.ReLU(),nn.Linear(w,w),nn.ReLU(),nn.Linear(w,2))
        self.value=nn.Sequential(nn.Linear(nv,w),nn.ELU(),nn.Linear(w,w),nn.ELU(),nn.Linear(w,1))
        self.logstd=nn.Parameter(t.full((2,),math.log(std)))
        for net in (self.actor,self.value):
            for layer in net[::2]:
                nn.init.orthogonal_(layer.weight,math.sqrt(2))
                nn.init.zeros_(layer.bias)
        self.actor[-1].weight.data.mul_(.02)
        self.value[-1].weight.data.mul_(.2)
        if arch=="gru":self.actor=RecurrentActor(n,w)
        if arch=="adaptive":self.actor=AdaptiveActor(n,w)

    def actor_init(self,path):
        p=np.load(path)
        for i,l in enumerate(self.actor[::2]):
            with t.no_grad():
                n=len(p[f"w{i}"])
                k=p[f"w{i}"].shape[1]
                # Preserve the larger network's new units, while copying the trained block.
                l.weight[:n].mul_(0)
                l.weight[:n,:k].copy_(t.as_tensor(p[f"w{i}"],device=l.weight.device))
                l.bias[:n].copy_(t.as_tensor(p[f"b{i}"],device=l.bias.device))

def log_density(z,mu,logstd):
    base=(-.5*((z-mu)*(-logstd).exp()).square()-logstd-.5*math.log(2*math.pi))
    return (base-2*(math.log(2)-z-F.softplus(-2*z))).sum(-1)

def save(path,model,opt,step,score,args):
    temp=path.with_suffix(".tmp")
    t.save(dict(params=model.state_dict(),optimizer=opt.state_dict(),steps=step,score=score,
                torch_rng=t.get_rng_state(),cuda_rng=t.cuda.get_rng_state() if t.cuda.is_available() else None,
                args=vars(args)),temp)
    temp.replace(path)
    out={}
    if isinstance(model.actor,(RecurrentActor,AdaptiveActor)):
        return
    for i,l in enumerate(model.actor[::2]):
        out[f"w{i}"]=l.weight.detach().cpu().numpy()
        out[f"b{i}"]=l.bias.detach().cpu().numpy()
    np.savez(path.with_suffix(".npz"),**out)

def create(args,n,eval=False,case=-1,variant=None):
    return Car(n,args.device,args.dt,args.history,eval,case,variant,getattr(args,"body_random",False),getattr(args,"terrain",False))

@t.no_grad()
def validate(m,args):
    with t.random.fork_rng(devices=[t.cuda.current_device()] if args.device=="cuda" else []):
        t.manual_seed(77124)
        rewards=[]; velocities=[]; angles=[]; completed=[]
        ev=create(args,40,True,8)
        ev.tracking=1.
        for case in (1,3,6):
            ev.scenario=case
            ev.reset(t.ones(ev.n,dtype=t.bool,device=args.device))
            ev.commands()
            obs,_=ev.observe(record=True)
            alive=t.ones(ev.n,dtype=t.bool,device=args.device)
            vt=t.zeros(ev.n,device=args.device); ang=vt.clone(); rew=vt.clone()
            for _ in range(round(4/args.dt)):
                r,fail,_,obs,_,rec=ev.step(m.actor(obs).tanh())
                vt+=alive*(rec[:,0]-rec[:,1]).square()
                ang+=alive*rec[:,4].square()
                rew+=alive*r
                alive&=~fail
                ev.reset(fail)
                ev.commands(fail)
                obs,_=ev.observe()
            scale=round(4/args.dt)
            completed.append(alive.float().mean().item())
            velocities.append((vt/scale).mean().sqrt().item())
            angles.append((ang/scale).mean().sqrt().item())
            rewards.append((rew/scale).mean().item())
        return np.mean(rewards).item(),np.mean(completed).item(),np.mean(velocities).item(),np.mean(angles).item()

def train(args):
    t.manual_seed(args.seed)
    t.set_num_threads(4)
    t.set_float32_matmul_precision("high")
    env=create(args,args.n)
    env.tracking=args.tracking
    env.domain=args.domain
    env.height_track=args.height_track
    env.agile=args.agile
    path=ROOT/"models"/args.name
    path.mkdir(parents=True,exist_ok=True)
    model=Net(env.dims,env.critic_dims,args.width,args.std,args.arch).to(args.device)
    if args.warm:
        model.actor.load_state_dict({k[6:]:v for k,v in t.load(args.warm,map_location=args.device,weights_only=False)["params"].items() if k.startswith("actor.")})
    elif args.init:
        model.actor_init(args.init)
    anchor_weights={key:v.detach().clone() for key,v in model.actor.state_dict().items()}
    opt=t.optim.AdamW(model.parameters(),lr=args.lr,fused=args.device=="cuda",weight_decay=0)
    start_step=0
    best=-float("inf")
    if args.resume:
        s=t.load(path/"last.pt",map_location=args.device,weights_only=False)
        model.load_state_dict(s["params"]); opt.load_state_dict(s["optimizer"])
        start_step=s["steps"]; best=s["score"]
        t.set_rng_state(s["torch_rng"].cpu())
        if s["cuda_rng"] is not None: t.cuda.set_rng_state(s["cuda_rng"].cpu())
    n,H=args.n,args.horizon
    dev=args.device
    def arr(*shape):return t.empty(*shape,device=dev)
    ob=arr(H,n,env.dims); pv=arr(H,n,env.critic_dims); z=arr(H,n,2)
    values=arr(H,n); lp=arr(H,n); reward=arr(H,n); done=arr(H,n); nv=arr(H,n)
    fails=arr(H,n); adv=arr(H,n); effort=arr(H,n)
    gamma=math.exp(-args.dt/args.discount_seconds)
    lam=math.exp(-args.dt/args.gae_seconds)
    obs,priv=env.observe(record=True)
    start=time.monotonic()
    fields=("steps","wall_s","train_sps","rollout_reward","falls_per_1000_steps","action_rms",
            "kl","clip_fraction","value_ev","entropy_std","lr","validation_reward","validation_completion",
            "validation_speed_rmse_m_s","validation_pitch_rms_rad","gpu_reserved_mib","anchor_weight")
    with (path/"train.csv").open("a" if args.resume else "w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=fields)
        if not args.resume:
            writer.writeheader()
        nbuf=n*H
        for step in range(start_step+nbuf,args.steps+nbuf,nbuf):
            since=time.monotonic()
            progress=min(1., (0.34 if args.agile else 0.)+step/max(1,args.curriculum))
            env.progress=progress
            with t.no_grad():
                for j in range(H):
                    ob[j]=obs;pv[j]=priv
                    mu=model.actor(obs)
                    values[j]=model.value(priv).flatten()
                    sd=model.logstd.clamp(-4.,.2)
                    sample=mu+t.randn_like(mu)*sd.exp()
                    z[j]=sample
                    lp[j]=log_density(sample,mu,sd)
                    act=sample.tanh()
                    r,fail,timeout,new,new_priv,_=env.step(act)
                    reward[j]=r*.035
                    effort[j]=act.square().mean(1)
                    done[j]=fail|timeout
                    fails[j]=fail
                    nv[j]=model.value(new_priv).flatten()*(~fail)
                    env.reset(fail|timeout)
                    env.commands(fail|timeout)
                    obs,priv=env.observe()
                tail=t.zeros(n,device=dev)
                for j in reversed(range(H)):
                    tail=reward[j]+gamma*nv[j]-values[j]+gamma*lam*(1-done[j])*tail
                    adv[j]=tail
                target=(adv+values).flatten()
                advn=(adv.flatten()-adv.mean())/(adv.std()+1e-8)
                x=ob.flatten(0,1); p=pv.flatten(0,1); zz=z.flatten(0,1); ll=lp.flatten()
                if args.anchor:
                    old_mu=t.func.functional_call(model.actor,anchor_weights,x)
            kl=frac=t.tensor(0.,device=dev)
            coeff=args.anchor*max(0.,1-step/max(1,args.anchor_decay))
            for _ in range(args.epochs):
                for batch in t.randperm(nbuf,device=dev).split(args.batch):
                    mu=model.actor(x[batch])
                    sd=model.logstd.clamp(-4.,.2)
                    lg=log_density(zz[batch],mu,sd)-ll[batch]
                    ratio=lg.exp()
                    objective=t.minimum(ratio*advn[batch],ratio.clamp(1-args.clip,1+args.clip)*advn[batch])
                    critic=(model.value(p[batch]).flatten()-target[batch]).square().mean()
                    loss=-objective.mean()+.5*critic-args.entropy*sd.mean()
                    if args.arch=="adaptive":
                        loss=loss+.12*(model.actor.estimate(x[batch])-p[batch,-4:]).square().mean()
                    if coeff:
                        loss=loss+coeff*((mu-old_mu[batch])/.15).square().mean()
                    opt.zero_grad(set_to_none=True)
                    loss.backward()
                    nn.utils.clip_grad_norm_(model.parameters(),.6)
                    opt.step()
                with t.no_grad():
                    probe=t.arange(0,nbuf,max(1,nbuf//8192),device=dev)
                    delta=log_density(zz[probe],model.actor(x[probe]),model.logstd.clamp(-4.,.2))-ll[probe]
                    kl=((delta.exp()-1)-delta).mean()
                    frac=((delta.exp()-1).abs()>args.clip).float().mean()
                    if kl.item()>args.kl*1.5: break
            kl_num=float(kl)
            lr=opt.param_groups[0]["lr"]
            if kl_num>args.kl*1.5: lr=max(args.lr*.15,lr*.72)
            if kl_num<args.kl*.55: lr=min(args.lr,lr*1.06)
            opt.param_groups[0]["lr"]=lr
            ev=1-(target-values.flatten()).var()/(target.var()+1e-8)
            row=dict(steps=step,wall_s=time.monotonic()-start,train_sps=nbuf/(time.monotonic()-since),
                     rollout_reward=reward.mean().item()/.035,falls_per_1000_steps=fails.mean().item()*1000,
                     action_rms=effort.mean().sqrt().item(),kl=kl_num,clip_fraction=float(frac),
                     value_ev=float(ev),entropy_std=model.logstd.clamp(-4.,.2).exp().mean().item(),lr=lr,
                     anchor_weight=coeff,gpu_reserved_mib=(t.cuda.max_memory_reserved()/2**20 if dev=="cuda" else 0))
            i=step//nbuf
            if i in (1,4) or i%args.valevery==0 or step>=args.steps:
                rr,comp,rmse,angle=validate(model,args)
                row.update(validation_reward=rr,validation_completion=comp,
                           validation_speed_rmse_m_s=rmse,validation_pitch_rms_rad=angle)
                score=rr+2*comp
                if score>best:
                    best=score
                    save(path/"best.pt",model,opt,step,best,args)
                save(path/"last.pt",model,opt,step,best,args)
            writer.writerow(row);stream.flush()
            if i%4==0 or "validation_reward" in row:
                print(args.name,row,flush=True)

def parser():
    p=argparse.ArgumentParser()
    p.add_argument("--name",required=True)
    p.add_argument("--seed",type=int,default=101)
    p.add_argument("--route",choices=("raw",),default="raw")
    p.add_argument("--n",type=int,default=1024)
    p.add_argument("--width",type=int,default=128)
    p.add_argument("--arch",choices=("mlp","gru","adaptive"),default="mlp")
    p.add_argument("--history",type=int,default=0)
    p.add_argument("--dt",type=float,default=.005)
    p.add_argument("--device",default="cuda")
    p.add_argument("--steps",type=int,default=10_000_000)
    p.add_argument("--curriculum",type=int,default=3_000_000)
    p.add_argument("--horizon",type=int,default=128)
    p.add_argument("--batch",type=int,default=4096)
    p.add_argument("--epochs",type=int,default=3)
    p.add_argument("--valevery",type=int,default=12)
    p.add_argument("--std",type=float,default=.23)
    p.add_argument("--lr",type=float,default=.0003)
    p.add_argument("--clip",type=float,default=.16)
    p.add_argument("--kl",type=float,default=.012)
    p.add_argument("--discount-seconds",type=float,default=1.7)
    p.add_argument("--gae-seconds",type=float,default=.24)
    p.add_argument("--entropy",type=float,default=.001)
    p.add_argument("--anchor",type=float,default=0)
    p.add_argument("--anchor-decay",type=int,default=4_000_000)
    p.add_argument("--init",type=Path)
    p.add_argument("--warm",type=Path)
    p.add_argument("--tracking",type=float,default=1.)
    p.add_argument("--domain",type=float,default=0.)
    p.add_argument("--body-random",action="store_true")
    p.add_argument("--terrain",action="store_true")
    p.add_argument("--corrected",action="store_true")
    p.add_argument("--agile",action="store_true")
    p.add_argument("--height-track",type=float,default=0.)
    p.add_argument("--resume",action="store_true")
    return p
if __name__=="__main__":
    train(parser().parse_args())
