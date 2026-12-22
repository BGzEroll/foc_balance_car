import argparse
import csv
import json
from pathlib import Path
import numpy as np
import torch as t
from baseline import Baseline
from car_env import Car,CASES,ROOT
from ppo import Net

def metrics(trace,dt):
    valid=np.flatnonzero(trace[:,12]>.5)
    fail=len(valid)>0
    stop=valid[0]+1 if fail else len(trace)
    z=trace[:stop]
    vel=float(np.sqrt(np.mean((z[:,0]-z[:,1])**2)))
    yaw=float(np.sqrt(np.mean((z[:,2]-z[:,3])**2)))
    h=np.arctan2(np.sin(z[:,6]-z[:,7]),np.cos(z[:,6]-z[:,7]))
    e=z[:,8]-z[:,9]
    passed=not fail and vel<.14 and yaw<.7 and abs(h[-1])<.6
    # Errors and energy before failure; duration and failure reported independently.
    return dict(survived=int(not fail),passed=int(passed),seconds=stop*dt,
                speed_rmse_m_s=vel,yaw_rmse_rad_s=yaw,heading_end_rad=float(h[-1]),
                position_rmse_m=float(np.sqrt(np.mean(e**2))),
                pitch_rms_deg=float(np.degrees(np.sqrt(np.mean(z[:,4]**2)))),
                pitch_peak_deg=float(np.degrees(np.abs(z[:,4]).max())),
                roll_peak_deg=float(np.degrees(np.abs(z[:,5]).max())),
                wheel_current_peak_A=float(np.abs(z[:,10:12]).max()),
                near_limit_fraction=float((np.abs(z[:,10:12])>3.9).any(1).mean()),
                current_squared_integral=float((z[:,10:12]**2).sum()*dt))

def load_actor(path,env):
    if path.suffix==".pt":
        state=t.load(path,map_location="cpu",weights_only=False)
        model=Net(env.dims,env.critic_dims,state["args"]["width"],state["args"]["std"],state["args"].get("arch","mlp"))
        model.load_state_dict(state["params"])
        return lambda x:model.actor(x).tanh()
    p=np.load(path)
    w=[t.as_tensor(p[f"w{i}"]) for i in range(3)]
    b=[t.as_tensor(p[f"b{i}"]) for i in range(3)]
    def actor(x):
        for i in range(3):
            x=x@w[i].T+b[i]
            if i<2:x=x.relu()
        return x.tanh()
    return actor

@t.no_grad()
def run(args):
    t.set_num_threads(1)
    target=ROOT/"runs"
    target.mkdir(exist_ok=True)
    cases=args.cases if args.cases else range(len(CASES))
    result=[];traces={}
    for i in cases:
        t.manual_seed(args.seed+i)
        env=Car(args.n,"cpu",args.dt,args.history,True,i,variant=args.model_variant,legacy_slope=args.legacy_slope,identified=args.identified)
        env.horizon=round(args.seconds/args.dt)
        base=None if args.path else Baseline(args.n,args.dob,gain=(
            np.loadtxt(args.retuned,delimiter=",") if args.retuned and (i==9 or args.model_variant=="payload") else None))
        if base is None:actor=load_actor(args.path,env)
        ob,_=env.observe(True)
        data=[]
        for _ in range(env.horizon):
            a=actor(ob) if base is None else t.from_numpy(base.step(env))
            _,failed,_,ob,_,trace=env.step(a)
            data.append(trace)
            env.reset(failed)
            env.commands(failed)
            ob,_=env.observe()
            if base:base.reset(failed.numpy())
        z=t.stack(data).transpose(0,1).numpy()
        for j,seq in enumerate(z):
            row=metrics(seq,args.dt)
            row.update(method=args.name,case=CASES[i],repeat=j,dt=args.dt)
            result.append(row)
            if not row["survived"]:seq[round(row["seconds"]/args.dt):]=np.nan
        traces[str(i)]=z
        print(args.name,CASES[i],sum(int(x["survived"]) for x in result[-args.n:]),"/",args.n,flush=True)
    with (target/f"{args.name}.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(result[0]));writer.writeheader();writer.writerows(result)
    np.savez_compressed(target/f"{args.name}.npz",dt=args.dt,**traces)
    (target/f"{args.name}.json").write_text(json.dumps(vars(args),default=str,indent=2))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--name",required=True)
    p.add_argument("--path",type=Path)
    p.add_argument("--n",type=int,default=8)
    p.add_argument("--history",type=int,default=0)
    p.add_argument("--dt",type=float,default=.005)
    p.add_argument("--seconds",type=float,default=8.)
    p.add_argument("--seed",type=int,default=496721)
    p.add_argument("--cases",type=int,nargs="+")
    p.add_argument("--dob",action="store_true")
    p.add_argument("--retuned",type=Path)
    p.add_argument("--legacy-slope",action="store_true")
    p.add_argument("--identified",action="store_true")
    p.add_argument("--model-variant")
    run(p.parse_args())
