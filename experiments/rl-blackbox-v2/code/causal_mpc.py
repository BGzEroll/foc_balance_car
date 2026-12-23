"""Receding-horizon longitudinal reference using the current command and delayed measurements."""
import csv
import numpy as np
import osqp
import scipy.sparse as sp
import torch as t
from metrics import score
from plant import ROOT,StageCar
from preview import A,B,dt
from tasks import TEST


def controller(horizon):
    d=len(B);nx=(horizon+1)*d
    weight=np.tile([0.,95.,.28,.024,.025],(horizon+1,1))
    weight[-1,1:4]*=4
    dyn=sp.kron(sp.eye(horizon+1),sp.eye(d))-sp.kron(
        sp.diags([np.ones(horizon)],[-1],shape=(horizon+1,horizon+1)),sp.csc_matrix(A))
    u=sp.vstack((sp.csc_matrix((d,horizon)),sp.kron(sp.eye(horizon),sp.csc_matrix(-B[:,None]))))
    constraint=sp.vstack((sp.hstack((dyn,u)),sp.eye(nx+horizon)),format="csc")
    l=np.r_[np.zeros(nx),np.full(nx,-np.inf),np.full(horizon,-8.)]
    h=np.r_[np.zeros(nx),np.full(nx,np.inf),np.full(horizon,8.)]
    solver=osqp.OSQP()
    solver.setup(P=sp.diags(np.r_[weight.ravel(),np.full(horizon,.052)],format="csc"),
                 q=np.zeros(nx+horizon),A=constraint,l=l,u=h,warm_starting=True,
                 verbose=False,eps_abs=.004,eps_rel=.004,max_iter=600)
    return solver,nx,weight,l,h


def main():
    t.set_num_threads(1)
    rows=[];traces={}
    for index,task in enumerate(TEST):
        if task.name not in ("hard_step","brake","sine","reverse","rapid_reverse","large_recover"):continue
        seed=628011+index
        t.manual_seed(seed)
        n=4;env=StageCar(n,"cpu",task=task)
        solvers=[controller(68) for _ in range(n)]
        data=[];bad=0
        for _ in range(env.horizon):
            p,dp,_,_,yaw,yr,v,pos=env.est[:,:8].T
            vref,wref=env.cmd.T
            state=t.column_stack((pos-env.goal[:,0],v,p,dp,env.request.sum(1))).numpy()
            actions=[]
            for i,(solver,nx,w,l,h) in enumerate(solvers):
                q=np.zeros(len(l)-nx)
                q[1:nx:5]=-w[:,1]*float(vref[i])
                # Weight the terminal velocity error while the motion command is held.
                l[:5]=h[:5]=state[i]
                solver.update(q=q,l=l,u=h)
                result=solver.solve(raise_error=False)
                bad+=result.info.status_val not in (1,2)
                actions.append(np.clip(result.x[nx],-8,8))
            collective=t.tensor(actions,dtype=t.float32)
            d=yaw-env.goal[:,1]
            y=(-5.*t.atan2(d.sin(),d.cos())-1.5*(yr-wref)).clamp(-8+collective.abs(),8-collective.abs())
            _,failed,_,_,_,rec=env.step(t.column_stack((collective-y,collective+y))/8)
            data.append(rec.clone())
            env.reset(failed);env.commands(failed);env.observe()
        raw=t.stack(data).transpose(0,1).numpy()
        for i,z in enumerate(raw):
            hits=np.flatnonzero(z[:,12]>.5)
            if len(hits):z[hits[0]+1:]=np.nan
            rows.append(dict(method="causal_mpc",split="reference",case=task.name,kind=task.kind,tier=task.tier,
                             repeats=i,seed=seed,**score(z,task,dt)))
        traces[task.name]=raw
        print(task.name,sum(r["passed"] for r in rows[-n:]),"solver status outside solved",bad,flush=True)
    with (ROOT/"runs/causal_mpc.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    np.savez_compressed(ROOT/"runs/causal_mpc.npz",dt=dt,**traces)


if __name__=="__main__":main()
