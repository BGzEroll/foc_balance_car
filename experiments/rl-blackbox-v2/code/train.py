"""PPO with chronological recurrent minibatches and task-oriented rewards."""
import argparse
import csv
import json
import math
import time
from pathlib import Path
import numpy as np
import torch as t
from torch import nn
from torch.nn import functional as F
from plant import StageCar, ROOT

class Policy(nn.Module):
    def __init__(self,d,priv,width,arch,std=.16):
        super().__init__()
        self.arch=arch;self.width=width
        if arch in ("gru","adapt"):
            self.memory=nn.GRUCell(d,width)
            self.latent=nn.Linear(width,4) if arch=="adapt" else nn.Identity()
            nd=d+(4 if arch=="adapt" else width)
        else:
            nd=d
        self.actor=nn.Sequential(nn.Linear(nd,width),nn.ReLU(),nn.Linear(width,width),nn.ReLU(),nn.Linear(width,2))
        self.critic=nn.Sequential(nn.Linear(priv,width),nn.ELU(),nn.Linear(width,width),nn.ELU(),nn.Linear(width,1))
        self.logstd=nn.Parameter(t.full((2,),math.log(std)))
        for branch in (self.actor,self.critic):
            for l in branch[::2]:
                nn.init.orthogonal_(l.weight,math.sqrt(2));nn.init.zeros_(l.bias)
        self.actor[-1].weight.data.mul_(.025)
        self.critic[-1].weight.data.mul_(.2)

    def state(self,n,device):
        return t.zeros((n,self.width if self.arch!="mlp" else 0),device=device)

    def step(self,x,h):
        if self.arch=="mlp":return self.actor(x),h
        h=self.memory(x,h)
        return self.actor(t.cat((x,self.latent(h)),1)),h

    def sequence(self,x,h,reset):
        """After each transition, done zeros hidden state before the next observation."""
        if self.arch=="mlp":return self.actor(x),None
        mu=[];latent=[]
        for j in range(len(x)):
            u,h=self.step(x[j],h)
            mu.append(u)
            if self.arch=="adapt":latent.append(self.latent(h))
            h=h*(~reset[j])[:,None]
        return t.stack(mu),t.stack(latent) if latent else None

def logprob(z,mu,sd):
    ll=-.5*((z-mu)*(-sd).exp()).square()-sd-.5*math.log(2*math.pi)
    return (ll-2*(math.log(2)-z-F.softplus(-2*z))).sum(-1)

def train(a):
    t.set_num_threads(2);t.manual_seed(a.seed)
    t.set_float32_matmul_precision("high")
    env=StageCar(a.n,a.device,history=a.history,randomize=a.domain,legacy_reward=a.reward=="legacy")
    env.responsive=a.reward=="responsive"
    if a.mix_curriculum:
        env.curriculum_mix=(.35+1.95*t.linspace(0,1,a.n,device=a.device)).clamp(max=1.)
    net=Policy(env.dims,env.critic_dims,a.width,a.arch,a.std).to(a.device)
    if a.init_pt:
        source=t.load(a.init_pt,map_location=a.device,weights_only=False)["model"]
        net.load_state_dict({k:v for k,v in source.items() if not k.startswith("critic.") and k!="logstd"},strict=False)
    if a.init:
        weights=np.load(a.init)
        with t.no_grad():
            for i,l in enumerate(net.actor[::2]):
                l.weight.copy_(t.as_tensor(weights[f"w{i}"],device=a.device))
                l.bias.copy_(t.as_tensor(weights[f"b{i}"],device=a.device))
    anchor={n:v.detach().clone() for n,v in net.actor.state_dict().items()}
    opt=t.optim.Adam(net.parameters(),lr=a.lr,fused=a.device=="cuda",eps=1e-5)
    path=ROOT/"models"/a.name
    path.mkdir(parents=True,exist_ok=True)
    before=0; elapsed=0.
    if a.resume:
        restore=t.load(path/"last.pt",weights_only=False,map_location=a.device)
        net.load_state_dict(restore["model"])
        opt.load_state_dict(restore["optim"])
        before=restore["steps"]
        elapsed=restore.get("wall_s",0.)
        anchor=restore.get("anchor",anchor)
        t.set_rng_state(restore["rng"].cpu())
        if a.device=="cuda":t.cuda.set_rng_state(restore["cuda_rng"].cpu())
    H,n=a.horizon,a.n
    assert H%a.chunk==0
    def empty(*dims): return t.empty(*dims,device=a.device)
    x=empty(H,n,env.dims);y=empty(H,n,env.critic_dims);z=empty(H,n,2);reward=empty(H,n)
    prev_lp=empty(H,n);value=empty(H,n);bootstrap=empty(H,n);hidden=empty(H,n,net.state(1,a.device).shape[1])
    resets=t.zeros((H,n),device=a.device,dtype=t.bool)
    falls=t.zeros_like(resets);ta=empty(H,n)
    err=empty(H,n);response=empty(H,n);active=empty(H,n);yaw_err=empty(H,n)
    h=net.state(n,a.device)
    obs,priv=env.observe(True)
    gamma=math.exp(-env.dt/1.75);lam=math.exp(-env.dt/.30)
    steps=H*n
    epochs=2 if a.arch!="mlp" else 3
    lr=opt.param_groups[0]["lr"]
    start=time.monotonic()
    fields=("steps","wall_s","sps","r","falls_per_1000","moving_rmse","command_projection","turn_rmse",
            "kl","critic_ev","std","lr","torch_reserved_mib","backend_fault_total","anchor_weight")
    with (path/"train.csv").open("a" if before else "w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=fields)
        if not before:writer.writeheader()
        for step in range(before+steps,a.steps+steps,steps):
            mark=time.monotonic()
            env.motion_stage=min(1.,(.15 if a.init or a.init_pt else 0.)+step/a.curriculum)
            env.effort_weight=.025*max(0,min(1.,(step-a.steps*.68)/(a.steps*.32))) if a.reward!="legacy" else 0.
            with t.no_grad():
                for j in range(H):
                    x[j]=obs;y[j]=priv;hidden[j]=h
                    mu,h=net.step(obs,h)
                    sd=net.logstd.clamp(-4,-.50)
                    normal=mu+t.randn_like(mu)*sd.exp()
                    z[j]=normal;prev_lp[j]=logprob(normal,mu,sd)
                    value[j]=net.critic(priv).flatten()
                    r,fallen,timeout,new_obs,new_priv,rec=env.step(normal.tanh())
                    reward[j]=.045*r
                    bootstrap[j]=net.critic(new_priv).flatten()*(~fallen)
                    resets[j]=fallen|timeout;falls[j]=fallen
                    h=h*(~resets[j])[:,None]
                    active[j]=(rec[:,0].abs()>.055).float()
                    err[j]=(rec[:,0]-rec[:,1]).square()*active[j]
                    yaw_err[j]=(rec[:,2]-rec[:,3]).square()
                    response[j]=rec[:,0]*rec[:,1]
                    ta[j]=rec[:,0].square()
                    env.reset(resets[j]);env.commands(resets[j]);obs,priv=env.observe()
                carry=t.zeros(n,device=a.device)
                adv=empty(H,n)
                for j in reversed(range(H)):
                    carry=reward[j]+gamma*bootstrap[j]-value[j]+gamma*lam*carry*(~resets[j])
                    adv[j]=carry
                target=adv+value
                adv=(adv-adv.mean())/(adv.std()+1e-8)
            coef=a.anchor*max(0.,1-step/max(1,a.anchor_steps))
            kl=0.
            if a.arch=="mlp":
                chunks=H*n;L=1
            else:
                chunks=(H//a.chunk)*n;L=a.chunk
            for _ in range(epochs):
                klo=[]
                for ii in t.randperm(chunks,device=a.device).split(max(1,a.batch//L)):
                    if a.arch=="mlp":
                        rows=ii//n;worlds=ii%n
                        ob0=x[rows,worlds]
                        mean=net.actor(ob0);latent=None
                    else:
                        worlds=ii%n
                        off=(ii//n)*L
                        rows=off[None]+t.arange(L,device=a.device)[:,None]
                        ob0=x[rows,worlds]
                        mean,latent=net.sequence(ob0,hidden[off,worlds],resets[rows,worlds])
                    pp=y[rows,worlds]
                    sd=net.logstd.clamp(-4,-.50)
                    delta=logprob(z[rows,worlds],mean,sd)-prev_lp[rows,worlds]
                    ratio=delta.exp()
                    advantage=adv[rows,worlds]
                    policy=-t.minimum(ratio*advantage,ratio.clamp(.84,1.16)*advantage).mean()
                    vc=(net.critic(pp).squeeze(-1)-target[rows,worlds]).square().mean()
                    loss=policy+.50*vc-.0012*sd.mean()
                    if latent is not None:
                        loss=loss+.14*(latent-pp[...,-4:]).square().mean()
                    if coef:
                        with t.no_grad(): expert=t.func.functional_call(net.actor,anchor,ob0)
                        loss=loss+coef*((mean-expert)/.16).square().mean()
                    opt.zero_grad(set_to_none=True);loss.backward()
                    nn.utils.clip_grad_norm_(net.parameters(),.65);opt.step()
                    klo.append(((ratio-1)-delta).mean().detach())
                kl=float(t.stack(klo).mean())
                if kl>.021:break
            if kl>.018:lr=max(a.lr*.18,lr*.75)
            if kl<.006:lr=min(a.lr,lr*1.045)
            opt.param_groups[0]["lr"]=lr
            record=dict(steps=step,wall_s=elapsed+time.monotonic()-start,sps=steps/(time.monotonic()-mark),
                r=float(reward.mean())/.045,falls_per_1000=1000*float(falls.float().mean()),
                moving_rmse=float((err.sum()/active.sum().clamp_min(1)).sqrt()),
                command_projection=float(response.sum()/ta.sum().clamp_min(1)),turn_rmse=float(yaw_err.mean().sqrt()),
                kl=kl,critic_ev=float(1-(target-value).var()/(target.var()+1e-8)),std=float(net.logstd.detach().exp().mean()),
                lr=lr,backend_fault_total=int(env.backend_fault_count),anchor_weight=coef,torch_reserved_mib=t.cuda.max_memory_reserved()/2**20 if a.device=="cuda" else 0.)
            writer.writerow(record);f.flush()
            index=step//steps
            if index%5==0 or index==1:print(a.name,record,flush=True)
            if index%a.save_every==0 or index==1 or step>=a.steps:
                checkpoint=dict(model=net.state_dict(),optim=opt.state_dict(),
                                rng=t.get_rng_state(),cuda_rng=t.cuda.get_rng_state() if a.device=="cuda" else None,
                                args=vars(a),steps=step,wall_s=record["wall_s"],anchor=anchor)
                tmp=path/"writing.tmp"
                t.save(checkpoint,tmp)
                tmp.replace(path/f"step-{step}.pt")
                last=path/"last.pt"
                link=path/"writing-link"
                link.unlink(missing_ok=True)
                link.symlink_to(f"step-{step}.pt")
                link.replace(last)

def parser():
    p=argparse.ArgumentParser()
    p.add_argument("--name",required=True)
    p.add_argument("--arch",choices=("mlp","gru","adapt"),default="mlp")
    p.add_argument("--reward",choices=("motion","legacy","responsive"),default="motion")
    p.add_argument("--device",default="cuda")
    p.add_argument("--seed",type=int,default=101)
    p.add_argument("--n",type=int,default=1536)
    p.add_argument("--horizon",type=int,default=96)
    p.add_argument("--chunk",type=int,default=24)
    p.add_argument("--batch",type=int,default=6144)
    p.add_argument("--history",type=int,default=0)
    p.add_argument("--width",type=int,default=128)
    p.add_argument("--steps",type=int,default=12_000_000)
    p.add_argument("--curriculum",type=int,default=4_500_000)
    p.add_argument("--save-every",type=int,default=16)
    p.add_argument("--std",type=float,default=.16)
    p.add_argument("--lr",type=float,default=.00025)
    p.add_argument("--init",type=Path)
    p.add_argument("--init-pt",type=Path)
    p.add_argument("--anchor",type=float,default=0.)
    p.add_argument("--anchor-steps",type=int,default=4500000)
    p.add_argument("--domain",action="store_true")
    p.add_argument("--mix-curriculum",action="store_true")
    p.add_argument("--resume",action="store_true")
    return p
if __name__=="__main__":train(parser().parse_args())
