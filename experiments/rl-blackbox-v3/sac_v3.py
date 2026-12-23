"""GPU replay SAC. All replay samples come from this experiment's own rollouts."""
import argparse
from collections import deque
import copy
import math
import time

import torch
from torch import nn
from torch.nn import functional as F

from coach import Journal,criterion
from models import Actor,mlp,squashed_logp
from world import World,limit_torch


class Replay:
    def __init__(self, capacity, n, d, p, device):
        self.capacity=capacity//n*n
        self.n=n
        self.idx=0
        self.size=0
        self.data=[torch.empty((self.capacity,w),device=device) for w in (d,p,2,1,1,1,d,p)]
        self.device=device

    def push(self,*items):
        rows=slice(self.idx,self.idx+self.n)
        for buf,item in zip(self.data,items):
            buf[rows]=item.reshape(self.n,-1)
        self.idx=(self.idx+self.n)%self.capacity
        self.size=min(self.capacity,self.size+self.n)

    def sample(self,n):
        i=torch.randint(self.size,(n,),device=self.device)
        return [buf[i] for buf in self.data]

    def save(self,path):
        temp=path.with_suffix(".tmp")
        torch.save(dict(data=[item[:self.size].cpu() for item in self.data],size=self.size,idx=self.idx),temp)
        temp.replace(path)

    def load(self,path,legacy_discount=1.):
        if not path.exists():
            return
        content=torch.load(path,weights_only=True)
        size=content["size"]
        self.size=min(self.capacity,size)//self.n*self.n
        self.idx=self.size%self.capacity
        indices=(torch.arange(self.size)+content["idx"]-self.size)%size
        for dst,src in zip(self.data,content["data"]):
            dst[:self.size]=src[indices]
        self.data[4][:self.size]*=legacy_discount


def multi_step(pending,gamma):
    x0,p0,a0,r,failed,_,_,end_x,end_p=pending[0]
    reward=torch.zeros_like(r)
    discount=torch.zeros_like(r)
    keep=torch.ones_like(failed)
    valid=torch.ones_like(failed)
    for k,(_,_,_,r_,f_,to_,fault_,x_,p_) in enumerate(pending):
        weight=gamma**k
        reward+=weight*r_*keep
        discount=torch.where(keep,gamma*weight*(~f_),discount)
        end_x=torch.where(keep[:,None],x_,end_x)
        end_p=torch.where(keep[:,None],p_,end_p)
        valid&=~(keep&fault_)
        keep&=~(f_|to_)
    return x0,p0,a0,reward,discount,valid,end_x,end_p


def config():
    p=argparse.ArgumentParser()
    p.add_argument("--name",required=True)
    p.add_argument("--out",default="runs")
    p.add_argument("--seed",type=int,default=201)
    p.add_argument("--device",default="cuda")
    p.add_argument("--n",type=int,default=384)
    p.add_argument("--hz",type=int,choices=(50,100,200),default=100)
    p.add_argument("--width",type=int,default=128)
    p.add_argument("--history",type=int,default=0)
    p.add_argument("--steps",type=int,default=9_000_000)
    p.add_argument("--eval-every",type=int,default=950000)
    p.add_argument("--minibatch",type=int,default=1024)
    p.add_argument("--replay",type=int,default=520000)
    p.add_argument("--warmup",type=int,default=24000)
    p.add_argument("--updates",type=int,default=1)
    p.add_argument("--update-stride",type=int,default=2)
    p.add_argument("--nstep",type=int,default=1)
    p.add_argument("--entropy",type=float,default=-1.5)
    p.add_argument("--temperature",type=float,default=.012)
    p.add_argument("--lr",type=float,default=.00035)
    p.add_argument("--std",type=float,default=.15)
    p.add_argument("--logstd-max",type=float,default=.05)
    p.add_argument("--tau",type=float,default=2.)
    p.add_argument("--level",type=int,default=0)
    p.add_argument("--max-level",type=int,default=5)
    p.add_argument("--domain",action="store_true")
    p.add_argument("--switch",action="store_true")
    p.add_argument("--frontier",action="store_true")
    p.add_argument("--symmetric",action="store_true")
    p.add_argument("--variant",default="flat")
    p.add_argument("--reward",choices=("alive","shaped","tracking","legacy"),default="alive")
    p.add_argument("--schedule",choices=("fixed","gated"),default="gated")
    p.add_argument("--parent")
    p.add_argument("--resume",action="store_true")
    p.add_argument("--fresh-critic",action="store_true")
    p.add_argument("--actor-warm",type=int,default=0)
    return p.parse_args()


def run(c):
    torch.manual_seed(c.seed)
    torch.set_num_threads(1)
    torch.set_float32_matmul_precision("high")
    dev=c.device
    limit_torch(dev)
    def world(n, seed, level, evaluation=False):
        return World(n,dev,seed,hz=c.hz,level=level,history=c.history,domain=c.domain and not evaluation,
                     regime="flat" if evaluation else c.schedule,reward=c.reward,
                     variant=c.variant,switch=c.switch,frontier=c.frontier and not evaluation)
    env=world(c.n,c.seed+37,c.level)
    validator=world(96,93371,c.level,True)
    def validation_world(level):
        validator.generator.manual_seed(93371+level*577)
        validator.phase=level
        validator.reset(torch.ones(validator.n,dtype=torch.bool,device=dev))
        validator.commands()
        return validator
    actor=Actor(env.dims,c.width,"mlp",c.std,True,c.symmetric,c.logstd_max).to(dev)
    critics=nn.ModuleList([mlp([env.critic_dims+2,c.width,c.width,1],.25) for _ in range(2)]).to(dev)
    target=copy.deepcopy(critics).requires_grad_(False)
    log_temperature=nn.Parameter(torch.tensor(math.log(c.temperature),device=dev))
    act_optimizer=torch.optim.Adam(actor.parameters(),lr=c.lr,eps=1e-6,fused=dev=="cuda")
    val_optimizer=torch.optim.Adam(critics.parameters(),lr=c.lr,eps=1e-6,fused=dev=="cuda")
    ent_optimizer=torch.optim.Adam([log_temperature],lr=c.lr,eps=1e-6,fused=dev=="cuda")
    replay=Replay(c.replay,c.n,env.dims,env.critic_dims,dev)
    log=Journal(c)
    restored=log.restore(c)
    start=0
    if restored:
        actor.load_state_dict(restored["actor"])
        if c.resume or not c.fresh_critic:
            critics.load_state_dict(restored["critic"])
            target.load_state_dict(restored["target"])
        if c.resume:
            act_optimizer.load_state_dict(restored["optimizer"])
            val_optimizer.load_state_dict(restored["val_opt"])
            ent_optimizer.load_state_dict(restored["ent_opt"])
            log_temperature.data.copy_(restored["log_temperature"])
            start=restored["steps"]
            env.phase=restored["level"]
            env.generator.set_state(restored["world_rng"].cpu())
            discount=1. if "nstep" in restored["config"] else math.exp(-env.dt/c.tau)
            replay.load(log.path/"replay.pt",discount)
    gamma=math.exp(-env.dt/c.tau)
    pending=deque(maxlen=c.nstep)
    transition=torch.zeros((6,),device=dev)
    x,p=env.observe3(True)
    next_eval=start+c.eval_every
    best=-1.
    delay=0
    stamp=time.monotonic()
    action=torch.zeros((c.n,2),device=dev)
    interval=round(.045/env.dt)
    td=torch.tensor(0.,device=dev)
    for tick,step in enumerate(range(start+c.n,c.steps+c.n,c.n),1):
        with torch.no_grad():
            if step<=c.warmup and not c.parent:
                if tick%interval==1:
                    action=(2*torch.rand_like(action)-1)*.33
            else:
                m,s,_=actor(x)
                action=(m+torch.randn_like(m)*s.exp()).tanh()
            nx,np_,r,failed,timeout,record=env.controls(action)
            fault=record[:,32]>.5
            if c.nstep==1:
                replay.push(x,p,action,r,gamma*(~failed),~fault,nx,np_)
            else:
                pending.append((x,p,action,r,failed,timeout,fault,nx,np_))
                if len(pending)==c.nstep:
                    replay.push(*multi_step(pending,gamma))
            transition+=torch.stack(((failed&~fault).sum(),fault.sum(),r.sum(),
                                     (record[:,0]*record[:,1]).sum(),record[:,0].square().sum(),
                                     record[:,10:12].abs().mean(1).sum()))
            done=failed|timeout
            env.reset(done);env.commands(done)
            x,p=env.observe3()
        if replay.size>=c.warmup and tick%c.update_stride==0:
            for _ in range(c.updates):
                obs,priv,ap,reward,boot,valid,next_obs,next_priv=replay.sample(c.minibatch)
                alpha=log_temperature.detach().exp().clamp(.0005,.08)
                with torch.no_grad():
                    m,s,_=actor(next_obs)
                    z=m+torch.randn_like(m)*s.exp()
                    lp=squashed_logp(z,m,s).unsqueeze(-1)
                    xt=torch.cat((next_priv,z.tanh()),dim=-1)
                    qt=torch.minimum(target[0](xt),target[1](xt))-alpha*lp
                    reference=reward+boot*qt
                qa=torch.cat((priv,ap),dim=-1)
                td=sum((F.smooth_l1_loss(k(qa),reference,reduction="none",beta=.5)*valid).mean() for k in critics)
                val_optimizer.zero_grad(set_to_none=True)
                td.backward()
                torch.nn.utils.clip_grad_norm_(critics.parameters(),2.)
                val_optimizer.step()
                delay+=1
                if delay%2==0 and step>=c.actor_warm:
                    critics.requires_grad_(False)
                    m,s,_=actor(obs)
                    z=m+torch.randn_like(m)*s.exp()
                    lp=squashed_logp(z,m,s).unsqueeze(-1)
                    xa=torch.cat((priv,z.tanh()),dim=-1)
                    cost=(alpha*lp-torch.minimum(critics[0](xa),critics[1](xa)))*valid
                    act_optimizer.zero_grad(set_to_none=True)
                    cost.mean().backward()
                    torch.nn.utils.clip_grad_norm_(actor.parameters(),1.)
                    act_optimizer.step()
                    critics.requires_grad_(True)
                    temp=-(log_temperature*(lp.detach()+c.entropy)*valid).mean()
                    ent_optimizer.zero_grad(set_to_none=True)
                    temp.backward()
                    ent_optimizer.step()
                    with torch.no_grad():
                        log_temperature.clamp_(math.log(.0005),math.log(.08))
                        for t,s_ in zip(target.parameters(),critics.parameters()):
                            t.lerp_(s_,.008)
        if tick%256==0:
            fall,fault,r,g,d,iq=transition.tolist()
            log.write(dict(event="train",steps=step,level=env.phase,sps=round(256*c.n/(time.monotonic()-stamp)),
                           reward=r/(256*c.n),falls=fall,faults=fault,projection=g/max(d,.01),iq=iq/(256*c.n),
                           td=float(td.detach()),alpha=float(log_temperature.detach().exp()),
                           allocated_mib=torch.cuda.max_memory_reserved()/2**20 if dev=="cuda" else 0))
            stamp=time.monotonic()
            transition.zero_()
        if step>=next_eval or step>=c.steps:
            perf=criterion(validation_world,actor,env.phase,dev)
            guard=criterion(validation_world,actor,0,dev) if env.phase else perf
            log.write(dict(event="validation",steps=step,metrics=perf,anchor=guard))
            snapshot=dict(actor=actor.state_dict(),critic=critics.state_dict(),target=target.state_dict(),
                      optimizer=act_optimizer.state_dict(),val_opt=val_optimizer.state_dict(),
                      ent_opt=ent_optimizer.state_dict(),log_temperature=log_temperature.detach(),
                      steps=step,level=env.phase,world_rng=env.generator.get_state(),validation=perf)
            rank=perf["pass_rate"]+env.phase*.25 if guard["pass_rate"]>.65 else perf["pass_rate"]*.1
            rank+=.001*perf["survival_s"]+.018*math.exp(-18.*perf["quiet_rms"])*perf["alive"]
            if rank>best:
                best=rank
                log.save("best",**snapshot)
            log.save(f"step_{step}",**snapshot)
            if c.schedule=="gated" and env.phase<c.max_level and perf["pass_rate"]>=.76 and guard["pass_rate"]>=.85:
                env.phase+=1
                log.write(dict(event="promote",level=env.phase,steps=step))
            snapshot["level"]=env.phase
            log.save("latest",**snapshot)
            replay.save(log.path/"replay.pt")
            next_eval+=c.eval_every
            stamp=time.monotonic()


if __name__=="__main__":
    run(config())
