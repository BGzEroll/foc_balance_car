"""Independent closed-loop evaluator. No controllers are imported by either trainer."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import torch

from world import World
from protocol import BASE,SUITES,Challenge,request
from models import Actor
from evaluate import Reference
from train import Policy
from ppo import Net
import metrics

ARCHIVE=Path(__file__).resolve().parents[1]/"rl-blackbox-v2"


def load(a):
    if a.mode.startswith("LQI"):
        return None,None,0
    if a.model.suffix==".npz":
        weights=np.load(a.model)
        lookback=weights["w0"].shape[1]//16-1
        arrays={k:torch.as_tensor(weights[k],dtype=torch.float32) for k in weights.files}
        def run(x,h):
            for i in range(3):
                x=x@arrays[f"w{i}"].T+arrays[f"b{i}"]
                if i<2:
                    x=x.relu()
            return x.tanh(),h
        return run,None,lookback
    saved=torch.load(a.model,map_location="cpu",weights_only=False)
    with torch.random.fork_rng(devices=[]):
        if "config" in saved:
            cfg=saved["config"]
            model=Actor(19*(1+cfg["history"]),cfg["width"],cfg.get("kind","mlp"),cfg["std"],"target" in saved,
                        cfg.get("symmetric",False),cfg.get("logstd_max",.05),cfg.get("identify",False))
            model.load_state_dict(saved["actor"])
            model.disable_ident=a.mode=="no_ident"
            def run(x,h):
                m,_,h=model(x,h)
                return m.tanh(),h
            return (run,model.state(a.n,"cpu"),cfg["history"]),cfg,0
        cfg=saved["args"]
        h=cfg["history"]
        d=16*(1+h)
        if "model" in saved:
            model=Policy(d,d+10,cfg["width"],cfg.get("arch","mlp"),cfg["std"])
            model.load_state_dict(saved["model"])
            def run(x,h):
                m,h=model.step(x,h)
                return m.tanh(),h
            return run,model.state(a.n,"cpu"),h
        model=Net(d,d+10,cfg["width"],cfg["std"],cfg.get("arch","mlp"))
        model.load_state_dict(saved["params"])
        return lambda x,h:(model.actor(x).tanh(),h),None,h


def score(trace,case,dt):
    # Reuse the archived acceptance thresholds. Only the frozen new command generator differs.
    saved=metrics.command
    metrics.command=request
    result=metrics.score(trace,case,dt)
    metrics.command=saved
    body_up=1.-2.*np.sum(np.square(trace[:,18:20]),axis=1)
    result["body_lean_peak_deg"]=float(np.degrees(np.arccos(np.clip(np.nanmin(body_up),-1.,1.))))
    if isinstance(case,Challenge):
        t=np.arange(len(trace))*dt
        keep=np.isfinite(trace[:,14])
        references=request(case,t)
        quiet=(np.abs(references)<np.array([.035,.17])).all(1)&keep
        if quiet.any():
            drift=np.linalg.norm(np.diff(trace[:,14:16],axis=0,prepend=trace[0:1,14:16]),axis=1)
            result["zero_absolute_path_m"]=float(drift[quiet].sum())
            result["quiet_world_speed_rms"]=float(np.sqrt(np.mean(trace[quiet,1]**2)))
        else:
            result["zero_absolute_path_m"]=float("nan")
            result["quiet_world_speed_rms"]=float("nan")
        active=(np.abs(references[:,0])>.065)&keep
        for label,window in (("pre", (t>=max(.55,case.change_s-2))&(t<case.change_s)),
                             ("post", (t>=case.change_s)&(t<case.change_s+2)),
                             ("late", (t>=case.change_s+2)&(t<case.change_s+4))):
            use=window&active
            result[label+"_speed_rmse"]=float(np.sqrt(np.mean((trace[use,1]-references[use,0])**2))) if use.any() else float("nan")
        result["adaptation_s"]=float("nan")
        if case.change:
            size=round(.55/dt)
            def quality(i):
                demand=references[i:i+size,0]
                actual=trace[i:i+size,1]
                use=np.abs(demand)>.065
                if use.sum()<size*.40 or not np.isfinite(actual[use]).all():
                    return np.nan
                return np.linalg.norm((actual-demand)[use])/np.linalg.norm(demand[use])
            begin=round(case.change_s/dt)
            recent=[quality(i) for i in range(max(0,begin-3*size),max(0,begin-size),max(1,size//3))]
            reference=np.min([q for q in recent if np.isfinite(q)],initial=np.inf)
            if reference<.85:
                match=next((i for i in range(begin,len(trace)-2*size,max(1,size//5))
                            if np.maximum(quality(i),quality(i+size))<min(.85,reference+.13)),None)
                if match is not None:
                    result["adaptation_s"]=(match-begin)*dt
        if case.kind=="static":
            result["passed"]=int(result["passed"] and result["quiet_world_speed_rms"]<.035 and result["zero_absolute_path_m"]<.13)
    return result


@torch.inference_mode()
def collect(a,case,seed,loaded):
    fn,mem,legacy_history=loaded
    fresh=isinstance(fn,tuple)
    cfg=mem if fresh else {}
    if fresh:
        fn,mem,hist=fn
    else:
        hist=0
    hz=a.hz or (cfg["hz"] if fresh else 200)
    e=World(a.n,"cpu",seed,hz=hz,task=case,history=hist,
            orientation=cfg.get("orientation","gravity") if fresh else "gravity")
    e.history=legacy_history
    e.commands_raw=e.tensor(request(case,np.arange(e.horizon+4)*e.dt))
    if case.name=="contact_pitch":
        # Same settled top-edge support used in phase two.
        q=e.q
        pitch=1.74*torch.where(e.param[:,0]>0,1.,-1.)
        q[:,2]=.0323;q[:,3]=(pitch*.5).cos();q[:,5]=(pitch*.5).sin()
        e.est=e.read_sensors();e.ring[:]=e.est;e.goal=e.est[:,[7,4]]
        from world import gravity
        e.gravity_ring[:]=gravity(q)
    e.commands()
    e.observe(True)
    obs,_=e.observe3(True) if fresh else e.observe(False)
    if mem is not None:
        mem=mem.clone()
    base=Reference(a.n,a.mode=="LQI_retuned") if a.mode.startswith("LQI") else None
    initial_drive=e.strength.clone()
    records=[]
    for j in range(e.horizon):
        elapsed=j*e.dt
        if isinstance(case,Challenge) and case.bandwidth:
            e.tau.fill_(1./(2.*np.pi*case.bandwidth))
        if isinstance(case,Challenge) and case.change and elapsed>=case.change_s:
            since=elapsed-case.change_s
            if case.change in ("fade","mixed"):
                e.voltage.fill_(max(6.3,8.19-.31*since))
                e.strength.copy_((.72+.28*np.exp(-.22*since))*initial_drive)
            if case.change in ("step","mixed"):
                e.strength[:,0]=.67*initial_drive[:,0]
                e.tau.fill_(.0018)
            if case.change in ("jitter","mixed"):
                e.delay.fill_(.005+.003*np.sin(17.1*since)*np.cos(4.2*since))
                e.sensor_lag.fill_(.006+.0025*np.sin(8.21*since))
        if mem is not None and (a.mode=="forget" or (a.mode=="reset" and j==round(getattr(case,"change_s",3.1)/e.dt))):
            mem.zero_()
        if base:
            action=base.run(e)
        else:
            if fresh and a.history_keep is not None:
                obs=obs.clone()
                obs[:,19*(1+a.history_keep):]=0.
            action,mem=fn(obs,mem)
        _,_,_,fall,_,rec=e.controls(action)
        records.append(rec.clone())
        e.reset(fall);e.commands(fall)
        if mem is not None:
            mem=mem*(~fall)[:,None]
        if base:
            base.reset(fall)
        obs,_=e.observe3() if fresh else e.observe(False)
    if base:
        base.close()
    result=torch.stack(records).transpose(0,1).numpy()
    for r in result:
        failures=np.flatnonzero(r[:,12]>.5)
        if len(failures):
            r[failures[0]+1:]=np.nan
    return result,e.dt


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--name",required=True)
    p.add_argument("--model",type=Path)
    p.add_argument("--mode",choices=("policy","LQI","LQI_retuned","forget","reset","no_ident"),default="policy")
    p.add_argument("--split",choices=SUITES,default="val3")
    p.add_argument("--case",nargs="+")
    p.add_argument("--out",type=Path,default=Path("runs/eval"))
    p.add_argument("--n",type=int,default=8)
    p.add_argument("--history-keep",type=int,choices=(0,1,2,3))
    p.add_argument("--hz",type=int,choices=(50,100,200))
    a=p.parse_args()
    torch.set_num_threads(1)
    loaded=load(a)
    records,arrays=[],{}
    for j,case in enumerate(SUITES[a.split]):
        if a.case and case.name not in a.case:
            continue
        seed=BASE[a.split]+j
        traj,dt=collect(a,case,seed,loaded)
        scores=[dict(method=a.name,split=a.split,case=case.name,kind=case.kind,tier=case.tier,
                     repeats=k,seed=seed,hz=1/dt,**score(t,case,dt)) for k,t in enumerate(traj)]
        print(a.name,case.name,"passed",sum(x["passed"] for x in scores),"survived",sum(x["survived"] for x in scores),len(scores),flush=True)
        records.extend(scores)
        arrays[case.name]=traj
    a.out.mkdir(parents=True,exist_ok=True)
    with (a.out/(a.name+".csv")).open("w",newline="") as f:
        columns=list(dict.fromkeys(key for row in records for key in row))
        writer=csv.DictWriter(f,columns)
        writer.writeheader();writer.writerows(records)
    np.savez_compressed(a.out/(a.name+".npz"),dt=dt,**arrays)
    (a.out/(a.name+".json")).write_text(json.dumps(vars(a),default=str,indent=2))


if __name__=="__main__":
    main()
