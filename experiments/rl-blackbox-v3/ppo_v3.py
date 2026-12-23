"""Teacher-free on-policy optimization with optional hard KL rejection."""
import argparse
import copy
import math
import time

import torch
from torch.nn import functional as F

from coach import Journal, checkpoint, criterion
from models import Actor, gaussian_kl, inherit_actor, mlp, normal_logp
from world import World,limit_torch


def config():
    p=argparse.ArgumentParser()
    p.add_argument("--name",required=True)
    p.add_argument("--out",default="runs")
    p.add_argument("--seed",type=int,default=101)
    p.add_argument("--device",default="cuda")
    p.add_argument("--n",type=int,default=1024)
    p.add_argument("--hz",type=int,choices=(50,100,200),default=200)
    p.add_argument("--width",type=int,default=128)
    p.add_argument("--kind",choices=("mlp","gru","rma"),default="mlp")
    p.add_argument("--orientation",choices=("gravity","euler"),default="gravity")
    p.add_argument("--history",type=int,default=0)
    p.add_argument("--reward",choices=("alive","shaped","tracking","long_tracking","legacy"),default="alive")
    p.add_argument("--schedule",choices=("fixed","timed","gated"),default="gated")
    p.add_argument("--level",type=int,default=0)
    p.add_argument("--max-level",type=int,default=5)
    p.add_argument("--steps",type=int,default=22_000_000)
    p.add_argument("--horizon",type=int,default=128)
    p.add_argument("--minibatch",type=int,default=8192)
    p.add_argument("--chunk",type=int,default=16)
    p.add_argument("--eval-every",type=int,default=10)
    p.add_argument("--validate-worlds",type=int,default=96)
    p.add_argument("--lr",type=float,default=.00025)
    p.add_argument("--std",type=float,default=.18)
    p.add_argument("--tau",type=float,default=2.2)
    p.add_argument("--gae",type=float,default=.40)
    p.add_argument("--kl",type=float,default=.026)
    p.add_argument("--rollback",action="store_true")
    p.add_argument("--symmetric",action="store_true")
    p.add_argument("--domain",action="store_true")
    p.add_argument("--switch",action="store_true")
    p.add_argument("--frontier",action="store_true")
    p.add_argument("--actor-only-parent",action="store_true")
    p.add_argument("--identify",action="store_true")
    p.add_argument("--identify-weight",type=float,default=.24)
    p.add_argument("--focus",choices=("mixed","yaw","brake","periodic"),default="mixed")
    p.add_argument("--episode-seconds",type=float,default=5.5)
    p.add_argument("--neutral-command",action="store_true")
    p.add_argument("--variant",default="flat")
    p.add_argument("--parent")
    p.add_argument("--resume",action="store_true")
    return p.parse_args()


def run(c):
    if c.kind=="rma":
        c.identify=True
    torch.manual_seed(c.seed)
    torch.set_num_threads(1)
    torch.set_float32_matmul_precision("high")
    dev=c.device
    limit_torch(dev)
    def world(n, seed, level, evaluation=False):
        return World(n,dev,seed,hz=c.hz,level=level,history=c.history,domain=c.domain and not evaluation,
                     orientation=c.orientation, regime="flat" if evaluation else c.schedule,
                     reward=c.reward,variant=c.variant,switch=c.switch,frontier=c.frontier and not evaluation,
                     focus="mixed" if evaluation else c.focus,
                     episode_s=c.episode_seconds,
                     short_mix=c.episode_seconds>8. and not evaluation)
    env=world(c.n,c.seed+37,c.level)
    validator=world(c.validate_worlds,93371,c.level,True)
    def validation_world(level):
        validator.generator.manual_seed(93371+level*577)
        validator.phase=level
        validator.reset(torch.ones(validator.n,dtype=torch.bool,device=dev))
        validator.commands()
        return validator
    actor=Actor(env.dims,c.width,c.kind,c.std,symmetric=c.symmetric,identify=c.identify).to(dev)
    value=mlp([env.critic_dims,c.width,c.width,1],.25).to(dev)
    params=list(actor.parameters())+list(value.parameters())
    optimizer=torch.optim.Adam(params,lr=c.lr,eps=1e-5,fused=dev=="cuda")
    log=Journal(c)
    restore=log.restore(c)
    start=0
    step_size=c.n*c.horizon
    max_rank=-1.
    best_at_level={}
    acquired_guard=0.
    recent_bad=0
    rejected=0
    if restore:
        if c.actor_only_parent and not c.resume:
            inherit_actor(actor,restore)
        else:
            actor.load_state_dict(restore["actor"])
            value.load_state_dict(restore["critic"])
        if c.resume:
            optimizer.load_state_dict(restore["optimizer"])
            start=restore["steps"]
            env.phase=restore["level"]
            env.generator.set_state(restore["world_rng"].cpu())
            max_rank=restore.get("max_rank",-1.)
    if c.neutral_command and not c.resume:
        actor.neutralize_command_columns()
    lr=optimizer.param_groups[0]["lr"]
    x,p=env.observe3(True)
    hidden=actor.state(c.n,dev)
    H=c.horizon; N=c.n
    if H%c.chunk and c.kind!="mlp":
        raise ValueError("Rollout length must be divisible by recurrent chunk size")
    def zeros(*shape):
        return torch.zeros(H,N,*shape,device=dev)
    X=zeros(env.dims); P=zeros(env.critic_dims); Z=zeros(2); M=zeros(2); S=zeros(2)
    Y=zeros();V=zeros(); B=zeros(); Hidden=zeros(hidden.shape[-1])
    A=zeros();R=zeros().bool(); valid=zeros().bool(); E=zeros(5)
    discount=math.exp(-env.dt/c.tau)
    gae=math.exp(-env.dt/c.gae)
    for iteration,step in enumerate(range(start+step_size,c.steps+step_size,step_size),start=start//step_size+1):
        stamp=time.monotonic()
        if c.schedule=="timed":
            env.phase = min(c.max_level,c.level+int((c.max_level-c.level)*step/max(1,c.steps*.66)))
        with torch.no_grad():
            for j in range(H):
                X[j],P[j],Hidden[j]=x,p,hidden
                m,s,hidden=actor(x,hidden)
                z=m+torch.randn_like(m)*s.exp()
                M[j],S[j],Z[j]=m,s,z
                v=value(p).squeeze(-1)
                x,p,reward,failed,timeout,trace=env.controls(z.tanh())
                fault=trace[:,32]>.5
                valid[j]=~fault
                V[j]=v
                Y[j]=reward
                B[j]=value(p).squeeze(-1)*(~failed)
                end=failed|timeout
                R[j]=end
                E[j]=torch.column_stack((failed&~fault,fault,trace[:,0]*trace[:,1],trace[:,0].square(),
                                         trace[:,10:12].abs().mean(1)))
                hidden=hidden*(~end)[:,None]
                env.reset(end);env.commands(end)
                x,p=env.observe3()
            trace=torch.zeros_like(v)
            for j in reversed(range(H)):
                trace=(Y[j]+discount*B[j]-V[j]+discount*gae*trace*(~R[j]))*valid[j]
                A[j]=trace
            target=A+V
            weights=valid.float()
            count=weights.sum().clamp(min=1)
            avg=(A*weights).sum()/count
            spread=((A-avg).square()*weights).sum()/count
            adv=(A-avg)/(spread.sqrt()+1.e-6)
            old=normal_logp(Z,M,S)
        contiguous=c.kind!="mlp"
        L=c.chunk if contiguous else 1
        blocks=H*N//L
        probe=torch.arange(0,blocks,max(1,blocks//768),device=dev)
        def index(ids):
            worlds=ids%N
            first=ids//N*L
            if contiguous:
                return first[None,:]+torch.arange(L,device=dev)[:,None],worlds
            return first,worlds
        def prediction(ids):
            a,b=index(ids)
            if contiguous:
                m,s,predict=actor.sequence(X[a,b],Hidden[a[0],b],R[a,b])
            else:
                m,s,_=actor(X[a,b])
                predict=None
            return a,b,m,s,predict
        kl=0.
        for _ in range(3 if not contiguous else 2):
            if c.rollback:
                backup=[p.detach().clone() for p in params]
                old_opt=copy.deepcopy(optimizer.state_dict())
            for subset in torch.randperm(blocks,device=dev).split(c.minibatch//L):
                a,b,m,s,predict=prediction(subset)
                weight=weights[a,b]
                ratio=(normal_logp(Z[a,b],m,s)-old[a,b]).exp()
                advantage=adv[a,b]
                objective=torch.minimum(advantage*ratio,advantage*ratio.clamp(.82,1.18))
                output=value(P[a,b]).squeeze(-1)
                critic=F.smooth_l1_loss(output,target[a,b],reduction="none",beta=.45)
                objective=-.01*s.mean(-1)-objective+.6*critic
                if predict is not None:
                    objective+=c.identify_weight*(predict-P[a,b][...,-4:]).square().mean(-1)
                loss=(objective*weight).sum()/weight.sum().clamp_min(1)
                optimizer.zero_grad(set_to_none=True)
                loss.backward()
                torch.nn.utils.clip_grad_norm_(params,.70)
                optimizer.step()
            with torch.no_grad():
                a,b,mu,logstd,_=prediction(probe)
                kl=float((gaussian_kl(M[a,b],S[a,b],mu,logstd)*weights[a,b]).mean())
            if not math.isfinite(kl) or kl>c.kl:
                if c.rollback:
                    with torch.no_grad():
                        for par,previous in zip(params,backup):
                            par.copy_(previous)
                    optimizer.load_state_dict(old_opt)
                    rejected+=1
                lr=max(c.lr*.12,lr*.65)
                break
        if kl<c.kl*.25:
            lr=min(c.lr,lr*1.04)
        optimizer.param_groups[0]["lr"]=lr
        if iteration%3==0 or iteration==1:
            s=E.sum((0,1)).tolist()
            log.write(dict(event="train",steps=step,level=env.phase,
                           sps=round(step_size/(time.monotonic()-stamp)),reward=float(Y.mean()),
                           falls=s[0],faults=s[1],projection=s[2]/max(.01,s[3]),iq=s[4]/step_size,
                           kl=kl if math.isfinite(kl) else None,
                           rejected=rejected,lr=lr,std=float(actor.logstd.detach().exp().mean()),
                           allocated_mib=torch.cuda.max_memory_reserved()/2**20 if dev=="cuda" else 0))
        if iteration%c.eval_every==0 or step>=c.steps:
            perf=criterion(validation_world,actor,env.phase,dev)
            guard=criterion(validation_world,actor,0,dev) if env.phase else perf
            log.write(dict(event="validation",steps=step,metrics=perf,anchor=guard))
            rank=perf["pass_rate"]+env.phase*.25 if guard["pass_rate"]>.65 else perf["pass_rate"]*.1
            rank+=.001*perf["survival_s"]
            acquired_guard=max(acquired_guard,guard["pass_rate"])
            state=checkpoint(actor,optimizer,value,step,env.phase,env,perf)
            if rank>max_rank:
                max_rank=rank
                log.save("best",max_rank=max_rank,**state)
            old_record=best_at_level.get(env.phase)
            if old_record is None or perf["pass_rate"]>old_record[0]:
                best_at_level[env.phase]= (perf["pass_rate"],copy.deepcopy(actor.state_dict()),
                    copy.deepcopy(value.state_dict()),copy.deepcopy(optimizer.state_dict()))
                log.save(f"level{env.phase}_best",max_rank=max_rank,**state)
            log.save(f"step_{step}",max_rank=max_rank,**state)
            if c.schedule=="gated" and env.phase<c.max_level and perf["pass_rate"]>=.76 and guard["pass_rate"]>=.85:
                env.phase+=1
                recent_bad=0
                log.write(dict(event="promote",level=env.phase,steps=step))
            elif c.rollback and old_record is not None and (perf["pass_rate"]<old_record[0]-.23 or
                    (acquired_guard>.72 and guard["pass_rate"]<acquired_guard-.26)):
                recent_bad+=1
                if recent_bad>=2:
                    source=best_at_level.get(max(0,env.phase-1),best_at_level[env.phase])
                    actor.load_state_dict(source[1]);value.load_state_dict(source[2]);optimizer.load_state_dict(source[3])
                    lr=max(c.lr*.12,lr*.55)
                    optimizer.param_groups[0]["lr"]=lr
                    env.phase=max(c.level,env.phase-1)
                    recent_bad=0
                    hidden.zero_()
                    log.write(dict(event="validation_rollback",level=env.phase,steps=step,comparison=perf))
            else:
                recent_bad=0
            state=checkpoint(actor,optimizer,value,step,env.phase,env,perf)
            log.save("latest",max_rank=max_rank,**state)


if __name__=="__main__":
    run(config())
