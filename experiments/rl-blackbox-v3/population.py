"""Derivative-free policy search with full closed-loop rollouts, without a critic or demonstrations."""
import argparse
import math
import time

import torch
from torch.nn import functional as F

from coach import Journal,criterion
from models import Actor,inherit_actor
from world import World,gravity,limit_torch


class Population:
    def __init__(self,actor,c):
        self.actor=actor
        self.cfg=c
        self.layers=list(actor.net)[::2]
        self.shapes={name:tuple(value.shape) for name,value in actor.net.named_parameters()}
        self.keys=list(self.shapes)
        self.sizes=[math.prod(shape) for shape in self.shapes.values()]
        self.mean=torch.cat([p.detach().flatten() for p in actor.net.parameters()])
        sigma=[]
        for name,p in actor.net.named_parameters():
            scale=.010 if name.endswith("bias") else (.19 if name.startswith("4.") else .085)
            sigma.append(torch.full_like(p,scale))
        self.sigma=torch.cat([p.flatten() for p in sigma])
        self.reflection=actor.reflection

    def unpack(self,genotypes):
        return [item.reshape((-1,*shape)) for item,shape in zip(genotypes.split(self.sizes,dim=-1),self.shapes.values())]

    def load(self,center):
        params={k:v[0] for k,v in zip(self.keys,self.unpack(center))}
        self.actor.net.load_state_dict(params)

    def predict(self,x,layers):
        x=x.view(self.cfg.population,self.cfg.trials,-1)
        inputs=torch.cat((x,x*self.reflection),dim=1)
        for i,(weight,bias) in enumerate(zip(layers[::2],layers[1::2])):
            inputs=torch.bmm(inputs,weight.transpose(1,2))+bias[:,None]
            if i<2:
                inputs=F.silu(inputs)
        u,v=inputs.chunk(2,dim=1)
        return (.5*(u-v)).reshape(-1,2).tanh()

    def generation(self):
        n=self.cfg.population
        epsilon=torch.randn(n//2,len(self.mean),device=self.mean.device)
        perturb=torch.cat((epsilon,-epsilon))
        samples=self.mean+perturb*self.sigma
        samples[0]=self.mean
        return samples

    def update(self,samples,outcome):
        rank=outcome.topk(self.cfg.elite).indices
        elite=samples[rank]
        weights=torch.softmax(-torch.arange(self.cfg.elite,device=outcome.device)/(.45*self.cfg.elite),dim=0)
        next_mean=(elite*weights[:,None]).sum(0)
        spread=((elite-next_mean).square()*weights[:,None]).sum(0).sqrt().clamp(.009,.27)
        self.mean.lerp_(next_mean,.61)
        self.sigma.lerp_(spread,.24)
        return samples[rank[0]]


@torch.no_grad()
def recovery_check(env,actor):
    env.generator.manual_seed(108743)
    env.reset(torch.ones(env.n,dtype=torch.bool,device=env.device))
    magnitudes=env.tensor([45.,60.,74.,86.,94.])[env.world_index%5]*math.pi/180.
    pitch=magnitudes*env.param[:,0].sign()
    c,s=pitch.cos()[:,None],pitch.sin()[:,None]
    lower=c*env.box[:,1]-s*env.box[:,0]-s.abs()*env.box[:,2]-c.abs()*env.box[:,3]
    env.q[:,2]=torch.maximum(env.support_z,-lower.min(1).values-.00008)
    env.q[:,3]=(pitch*.5).cos()
    env.q[:,5]=(pitch*.5).sin()
    env.v[:,4]=env.param[:,1]*.74
    env.est=env.read_sensors();env.ring[:]=env.est;env.gravity_ring[:]=gravity(env.q)
    env.goal=env.est[:,[7,4]]
    env.commands()
    obs,_=env.observe3(True)
    alive=torch.ones(env.n,dtype=torch.bool,device=env.device)
    dwell=torch.zeros(env.n,device=env.device)
    recovered=torch.zeros_like(alive)
    for tick in range(env.horizon):
        u,_,_=actor(obs)
        obs,_,_,fall,_,r=env.controls(u.tanh())
        alive&=~fall
        upright=(gravity(env.q)[:,2]>.977)&(r[:,31]<.5)&(r[:,1].abs()<.12)
        dwell=torch.where(upright&alive,dwell+env.dt,0.)
        if tick*env.dt<=1.8:
            recovered|=dwell>=.35
        env.reset(fall);env.commands(fall);obs,_=env.observe3()
    good=alive&recovered
    return dict(pass_rate=float(good.float().mean()),alive=float(alive.float().mean()),
                bins=[float(good[env.world_index%5==i].float().mean()) for i in range(5)])


@torch.no_grad()
def train(c):
    torch.manual_seed(c.seed)
    torch.set_num_threads(1)
    torch.set_float32_matmul_precision("high")
    n=c.population*c.trials
    dev=c.device
    limit_torch(dev)
    e=World(n,dev,c.seed+37,hz=c.hz,level=c.level,history=c.history,regime="gated" if c.mixed_levels else "flat",
            reward="tracking",common_trials=c.trials,episode_s=4.6,variant=c.variant,switch=c.switch,focus=c.focus)
    v=World(96,dev,93371,hz=c.hz,level=c.level,history=c.history,regime="flat",
            reward="tracking",episode_s=5.5,variant=c.variant,switch=c.switch)
    if c.protect_recovery:
        recovery=World(50,dev,108743,hz=c.hz,history=c.history,level=0,episode_s=4.)
    def valid(level):
        v.generator.manual_seed(93371+level*577)
        v.phase=level
        v.reset(torch.ones(v.n,dtype=torch.bool,device=dev))
        v.commands()
        return v
    actor=Actor(e.dims,c.width,"mlp",c.std,symmetric=True).to(dev)
    learner=Population(actor,c)
    journal=Journal(c)
    saved=journal.restore(c)
    first=0
    previous_steps=0
    best=-1.
    accepted=None
    accepted_recovery=None
    if saved:
        if c.resume:
            actor.load_state_dict(saved["actor"])
        else:
            inherit_actor(actor,saved)
        learner.mean.copy_(torch.cat([p.detach().flatten() for p in actor.net.parameters()]))
        if not c.resume and c.history_sigma:
            old_inputs=saved["actor"]["net.0.weight"].shape[1]
            first_weights=learner.sigma[:learner.sizes[0]].view(learner.shapes["0.weight"])
            first_weights[:,old_inputs:].fill_(c.history_sigma)
        if c.resume:
            learner.mean.copy_(saved["mean"])
            learner.sigma.copy_(saved["sigma"])
            first=saved["generation"]
            previous_steps=saved["steps"]
            e.phase=saved["level"]
            best=saved["best_rank"]
            accepted=saved.get("accepted")
            accepted_recovery=saved.get("accepted_recovery")
    if c.protect and accepted is None:
        floor=criterion(valid,actor,max(0,e.phase-1),dev)
        accepted=dict(mean=learner.mean.clone(),sigma=learner.sigma.clone(),floor=floor["pass_rate"],
                      level=floor["level"],accepted_step=previous_steps)
        journal.write(dict(event="protected_baseline",steps=previous_steps,metrics=floor))
    if c.protect_recovery and accepted_recovery is None:
        anchor=recovery_check(recovery,actor)
        accepted_recovery=dict(mean=learner.mean.clone(),sigma=learner.sigma.clone(),score=anchor["pass_rate"],
                             level=e.phase,steps=previous_steps)
        journal.write(dict(event="recovery_baseline",steps=previous_steps,metrics=anchor))
    regressed=0
    for i in range(first+1,c.generations+1):
        start=time.monotonic()
        samples=learner.generation()
        nets=learner.unpack(samples)
        e.generator.manual_seed(c.seed+1007+17*(i//2))
        e.reset(torch.ones(n,dtype=torch.bool,device=dev))
        e.commands()
        obs,_=e.observe3(True)
        live=torch.ones(n,dtype=torch.bool,device=dev)
        numerical=torch.zeros(n,dtype=torch.bool,device=dev)
        score=torch.zeros(n,device=dev)
        drift=torch.zeros(n,device=dev)
        energy=torch.zeros(n,device=dev)
        gain=torch.zeros(n,device=dev)
        command=torch.zeros(n,device=dev)
        wheel_error=torch.zeros((n,2),device=dev)
        wheel_target=torch.zeros_like(wheel_error)
        wheel_gain=torch.zeros_like(wheel_error)
        distance=torch.zeros(n,device=dev)
        heading0=e.est[:,4].clone()
        pos0=e.q[:,:2].clone()
        previous_xy=pos0.clone()
        lifespan=torch.zeros(n,device=dev)
        horizon=e.horizon
        for _ in range(horizon):
            action=learner.predict(obs,nets)
            obs,_,_,fall,_,rec=e.controls(action)
            live&=~fall
            numerical|=rec[:,32]>.5
            if c.quiet_gate and e.phase==0:
                xy=rec[:,14:16]
                distance+=(xy-previous_xy).norm(dim=1)*live
                previous_xy.copy_(xy)
            u,body,w,turn=rec[:,:4].T
            moving=u.abs()>.05
            quiet=w.abs()<.16
            quiet_motion= (~moving)&quiet
            upright=(1-(rec[:,4]/.45).square()).clamp_min(0.)
            vtask=1/(1+(body-u).abs()/(.05+.30*u.abs()))
            wtask=1/(1+(turn-w).abs()/(.21+.30*w.abs()))
            stay=1/(1+rec[:,14].abs()/.075)
            # Only the stationary introduction weights upright posture directly.
            bonus=.9*upright*quiet_motion if e.phase==0 else 0.
            if c.focus=="yaw" and e.phase>0:
                orient=1/(1+3.*(rec[:,7]-rec[:,6]).sin().abs())
                score+=live*(.30+.36*vtask+.58*wtask+.14*orient+.20*stay*(~moving))
            else:
                score+=live*(.35+.55*vtask+.23*wtask+.20*stay*quiet_motion+bonus)
            if c.focus=="recovery":
                vertical=gravity(e.q)[:,2]
                recovered=1/(1+((1-vertical)/.09).square())
                score+=live*e.recovery_lanes*(.80*recovered+.34*stay)
            if c.focus=="brake":
                score+=live*(~moving)*(.48/(1+(body.abs()/.065).square()))
            drift+=live*body.square()*quiet_motion
            energy+=live*rec[:,10:12].square().mean(1)
            lifespan+=live
            gain+=(live*u*body)
            command+=u.square()
            if c.task_objective:
                x=rec[:,[0,2]]
                y=rec[:,[1,3]]*live[:,None]
                use=x.abs()>e.tensor([.053,.16])
                wheel_error+=(x-y).square()*use
                wheel_target+=x.square()*use
                wheel_gain+=x*y*use
            e.reset(fall);e.commands(fall)
            obs,_=e.observe3()
        score=score/horizon
        outcome=score.reshape(c.population,c.trials).mean(1)
        # Give priority to candidates that work across all shared trials.
        outcome+=.75*live.reshape(c.population,c.trials).float().mean(1)
        if c.quiet_gate and e.phase==0:
            quiet_v=(drift/horizon).sqrt()
            resid=(e.q[:,:2]-pos0).norm(dim=1)
            turn=e.angle()[2]-heading0
            heading=torch.atan2(turn.sin(),turn.cos()).abs()
            passed=live&(quiet_v<.055)&(distance<.16)&(resid<.12)&(heading<.20)
            cost=.40/(1+distance/.12)+.32/(1+quiet_v/.045)+.22/(1+heading/.2)
            outcome+=(1.10*passed+cost*live).reshape(c.population,c.trials).mean(1)
        if c.task_objective and e.phase>0:
            active=wheel_target>.01
            rel=(wheel_error/wheel_target.clamp_min(.01)).sqrt()
            response=wheel_gain/wheel_target.clamp_min(.01)
            matched=(~active)|((rel<.85)&(response>.50))
            quality=((1-rel).clamp(-.55,.8)*active).sum(1)/active.sum(1).clamp_min(1)
            eligibility=live & matched.all(1) & ((drift/horizon).sqrt()<.065)
            outcome+=(.9*eligibility+.55*quality*live).reshape(c.population,c.trials).mean(1)
        champion=learner.update(samples,outcome)
        k=int(outcome.argmax())
        obs_range=slice(k*c.trials,(k+1)*c.trials)
        steps=previous_steps+(i-first)*n*horizon
        journal.write(dict(event="train",steps=steps,generation=i,level=e.phase,
                           sps=round(n*horizon/(time.monotonic()-start)),reward=float(outcome.max()),
                           alive=float(live[obs_range].float().mean()),fall_worlds=int(((~live)&(~numerical)).sum()),
                           numerical_worlds=int(numerical.sum()),
                           survival_s=float(lifespan[obs_range].mean()*e.dt),
                           rms=float((drift[obs_range].mean()/horizon).sqrt()),
                           iq=float((energy[obs_range].mean()/horizon).sqrt()),
                           projection=float(gain[obs_range].sum()/command[obs_range].sum().clamp_min(.01)),
                           sigma=float(learner.sigma.mean()),
                           allocated_mib=torch.cuda.max_memory_reserved()/2**20 if dev=="cuda" else 0))
        if i%c.eval_every==0 or i==c.generations:
            learner.load(champion)
            perf=criterion(valid,actor,e.phase,dev)
            guard=criterion(valid,actor,0,dev) if e.phase else perf
            prior=(criterion(valid,actor,accepted["level"],dev) if c.protect and accepted["level"]>0
                   else guard)
            recovery_score=recovery_check(recovery,actor) if c.protect_recovery else None
            journal.write(dict(event="validation",steps=steps,metrics=perf,anchor=guard,protected=prior,recovery=recovery_score))
            rank=perf["pass_rate"]+.23*e.phase+.006*perf["survival_s"] if guard["pass_rate"]>.55 else .006*perf["survival_s"]
            if recovery_score:
                rank+=.85*recovery_score["pass_rate"]
            state=dict(actor=actor.state_dict(),generation=i,steps=steps,level=e.phase,mean=learner.mean,
                       sigma=learner.sigma,validation=perf,best_rank=max(best,rank),accepted=accepted,
                       accepted_recovery=accepted_recovery)
            if rank>best:
                journal.save("best",**state)
                best=rank
            journal.save(f"step_{steps}",**state)
            recovery_preserved=not recovery_score or recovery_score["pass_rate"]>=accepted_recovery["score"]-.07
            if e.phase<c.max_level and perf["pass_rate"]>.77 and guard["pass_rate"]>.82 and recovery_preserved:
                if c.protect:
                    accepted=dict(mean=champion.detach().clone(),sigma=learner.sigma.clone(),
                                  floor=perf["pass_rate"],level=e.phase,accepted_step=steps)
                e.phase+=1
                # Retain the winning distribution and regain exploration at the next difficulty.
                learner.sigma.mul_(1.14).clamp_(max=.24)
                journal.write(dict(event="promote",steps=steps,level=e.phase))
            if c.protect:
                needs_restore=(accepted["floor"]>.65 and prior["level"]==accepted["level"] and
                               prior["pass_rate"]<accepted["floor"]-.20)
                regressed=regressed+1 if needs_restore else 0
                if regressed>=2:
                    learner.mean.copy_(accepted["mean"])
                    learner.sigma.copy_((accepted["sigma"]*.67).clamp_min(.009))
                    learner.load(learner.mean)
                    e.phase=accepted["level"]
                    regressed=0
                    journal.write(dict(event="validation_rollback",steps=steps,level=e.phase,
                                       restored_step=accepted["accepted_step"],protected=prior))
                state["accepted"]=accepted
                state["actor"]=actor.state_dict()
            if recovery_score:
                measured=recovery_score["pass_rate"]
                if measured>accepted_recovery["score"]:
                    accepted_recovery=dict(mean=champion.detach().clone(),sigma=learner.sigma.clone(),score=measured,
                                          level=e.phase,steps=steps)
                elif measured<accepted_recovery["score"]-.14:
                    learner.mean.copy_(accepted_recovery["mean"])
                    learner.sigma.copy_((accepted_recovery["sigma"]*.68).clamp_min(.009))
                    learner.load(learner.mean)
                    e.phase=accepted_recovery["level"]
                    journal.write(dict(event="recovery_rollback",steps=steps,level=e.phase,
                                       restored_step=accepted_recovery["steps"],recovery=recovery_score))
                state["accepted_recovery"]=accepted_recovery
                state["actor"]=actor.state_dict()
            state["level"]=e.phase
            journal.save("latest",**state)


def config():
    p=argparse.ArgumentParser()
    p.add_argument("--name",required=True)
    p.add_argument("--out",default="runs")
    p.add_argument("--seed",type=int,default=606)
    p.add_argument("--device",default="cuda")
    p.add_argument("--hz",type=int,choices=(50,100,200),default=100)
    p.add_argument("--population",type=int,default=144)
    p.add_argument("--elite",type=int,default=18)
    p.add_argument("--trials",type=int,default=6)
    p.add_argument("--width",type=int,default=24)
    p.add_argument("--history",type=int,default=0)
    p.add_argument("--history-sigma",type=float,default=0.)
    p.add_argument("--std",type=float,default=.14)
    p.add_argument("--level",type=int,default=0)
    p.add_argument("--max-level",type=int,default=5)
    p.add_argument("--generations",type=int,default=110)
    p.add_argument("--eval-every",type=int,default=4)
    p.add_argument("--parent")
    p.add_argument("--resume",action="store_true")
    p.add_argument("--variant",default="flat")
    p.add_argument("--switch",action="store_true")
    p.add_argument("--task-objective",action="store_true")
    p.add_argument("--focus",choices=("mixed","yaw","recovery","brake","periodic"),default="mixed")
    p.add_argument("--mixed-levels",action="store_true")
    p.add_argument("--protect",action="store_true")
    p.add_argument("--quiet-gate",action="store_true")
    p.add_argument("--protect-recovery",action="store_true")
    c=p.parse_args()
    c.symmetric=True
    return c


if __name__=="__main__":
    train(config())
