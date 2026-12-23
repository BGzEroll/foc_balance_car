"""Constrained preview solution on the archived longitudinal linearization.

This is an optimistic reference with future commands and no wheel slip, not a
causal deployment policy or a certified bound on the nonlinear plant.
"""
import csv
import json
import numpy as np
import scipy.sparse as sp
from scipy.linalg import expm
import osqp
from pathlib import Path
from tasks import TEST,SWEEP,command

R=Path(__file__).resolve().parents[1]
p=json.loads((R.parents[1]/"experiments/lqi-tune-20261206/baseline-design.json").read_text())
Z=np.zeros((5,5)); Z[:4,:4]=np.array(p["A"])[:4,:4]
Z[:4,4]=np.array(p["B"])[:4,0]
dt=.005
E=expm(Z*dt)
A=E.copy();A[-1]=0
B=np.array([0.,0.,0.,0.,1.])

def plan(task):
    n=round(task.duration/dt);d=5
    t=np.arange(n)*dt
    cmd=command(task,t)
    aug_v=np.r_[cmd[:,0],0.]
    reference=np.zeros((n+1,d));reference[:,1]=aug_v
    reference[:,0]=np.cumsum(aug_v)*dt
    weights=np.array([.12,55.,.25,.016,.015])
    nx=(n+1)*d
    diag=np.r_[np.tile(weights,n+1),np.full(n,.020)]
    obj=-np.r_[(reference*weights).ravel(),np.zeros(n)]
    intact=sp.kron(sp.eye(n+1),sp.eye(d),format="csc")-sp.kron(sp.diags([np.ones(n)],[-1],shape=(n+1,n+1)),sp.csc_matrix(A),format="csc")
    u=sp.vstack((sp.csc_matrix((d,n)),sp.kron(sp.eye(n),sp.csc_matrix(-B[:,None]))))
    dynamics=sp.hstack((intact,u),format="csc")
    low=np.r_[np.tile([-np.inf,-np.inf,-.80,-np.inf,-np.inf],n+1),np.full(n,-8.)]
    high=-low
    C=sp.vstack((dynamics,sp.eye(nx+n)),format="csc")
    solver=osqp.OSQP()
    solver.setup(P=sp.diags(diag,format="csc"),q=obj,A=C,l=np.r_[np.zeros(nx),low],
                 u=np.r_[np.zeros(nx),high],verbose=False,polishing=False,eps_abs=.002,
                 eps_rel=.002,max_iter=16000)
    q=solver.solve(raise_error=False)
    return cmd,q.x[:nx].reshape(n+1,d) if q.x is not None else None,q.info.status


if __name__=="__main__":
    rows=[]
    for task in [x for x in TEST if x.kind in ("step","reverse","sine","brake")]+SWEEP:
        cmd,x,ret=plan(task)
        if x is None:continue
        use=np.abs(cmd[:,0])>=.055
        actual=x[:-1,1]
        rows.append(dict(case=task.name,oscillation_Hz=1/task.period,amplitude_m_s=task.amplitude,
                         status=ret,active_ref_RMS=float(np.sqrt(np.mean(cmd[use,0]**2))),
                         ideal_RMSE=float(np.sqrt(np.mean((actual[use]-cmd[use,0])**2))),
                         ideal_command_projection=float(np.dot(actual[use],cmd[use,0])/np.dot(cmd[use,0],cmd[use,0])),
                         max_tilt_deg=float(np.degrees(np.abs(x[:,2]).max())),max_iq_per_side=float(.5*np.abs(x[:,4]).max())))
        print(rows[-1],flush=True)
    with (R/"runs"/"preview.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
