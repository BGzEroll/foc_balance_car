"""Causal velocity-feedback teacher. Used for training, never in Actor inference."""
import json
from pathlib import Path
import numpy as np
import torch as t
from scipy.linalg import expm,solve_discrete_are
from plant import ROOT,car_env
REPO=car_env.REPO

def gains():
    d=json.loads((REPO/"experiments/lqi-tune-20261206/baseline-design.json").read_text())
    A=np.array(d["A"])[:4,:4];B=np.array(d["B"])[:4,0,None]
    H=np.zeros((5,5));H[:4,:4]=A;H[:4,4:5]=B
    E=expm(.005*H);E[4,:]=0
    G=np.array([[0],[0],[0],[0],[1.]])
    out=[]
    for ix,q in ((slice(None),[60.,160.,6.,.24,.014]),(slice(1,None),[190.,6.,.18,.014])):
        s=E[ix,ix];g=G[ix];Q=np.diag(q)
        X=solve_discrete_are(s,g,Q,np.array([[.38]]))
        out.append(np.linalg.solve(.38+g.T@X@g,g.T@X@s)[0])
    return out

class DirectTeacher:
    def __init__(self,env):
        self.e=env
        self.hold=t.zeros(env.n,device=env.device)
        self.yaw=t.zeros_like(self.hold)
        self.moving=t.zeros_like(self.hold,dtype=t.bool)
        self.rolling=t.zeros_like(self.hold,dtype=t.bool)
        self.stop_speed=t.zeros_like(self.hold)
        self.K0,self.K1=[env.tensor(w) for w in gains()]
    def reset(self,mask):
        z=self.e.read_sensors()
        self.hold=t.where(mask,z[:,7],self.hold)
        self.yaw=t.where(mask,z[:,4],self.yaw)
        self.moving&=~mask
        self.rolling&=~mask
    def policy(self):
        env=self.e
        z=env.read_sensors()
        p,rate,yr,v,pos=z[:,0],z[:,1],z[:,5],z[:,6],z[:,7]
        vg,wg=env.cmd.T
        moving=vg.abs()>.035
        released=~moving&self.moving
        self.stop_speed=t.where(released,v,self.stop_speed)
        self.rolling=(self.rolling|released)&(~moving)&(v.abs()>.06)&(v*self.stop_speed>0)
        self.hold=t.where(moving|self.rolling,pos,self.hold)
        self.moving=moving
        z1=t.column_stack((v-vg,p,rate,env.request.sum(1)))
        z0=t.cat(((pos-self.hold)[:,None],z1),1)
        c=t.where(moving,-(z1@self.K1),-(z0@self.K0)).clamp(-8,8)
        self.yaw+=wg*env.dt
        d=z[:,4]-self.yaw
        yaw=(-5.5*t.atan2(d.sin(),d.cos())-1.55*(yr-wg)).clamp(-8+c.abs(),8-c.abs())
        return t.column_stack((c-yaw,c+yaw))/8

if __name__=="__main__":
    from plant import StageCar
    from tasks import VALID
    from metrics import score
    t.set_num_threads(1)
    for task in VALID:
        e=StageCar(4,"cpu",task=task)
        expert=DirectTeacher(e);expert.reset(t.ones(e.n,dtype=t.bool))
        data=[]
        for j in range(e.horizon):
            _,f,_,_,_,r=e.step(expert.policy())
            data.append(r)
            e.reset(f);expert.reset(f);e.commands(f)
        vals=[]
        for s in t.stack(data).transpose(0,1).numpy():
            end=np.flatnonzero(s[:,12]>.5)
            if len(end):s[end[0]+1:]=np.nan
            vals.append(score(s,task,.005))
        print(task.name,sum(r["passed"] for r in vals),float(np.nanmean([r["speed_gain"] for r in vals])),flush=True)
