"""Imitation initialization. No controller is called by the exported actor."""
import argparse
import csv
import numpy as np
import torch as t
from ppo import Net,ROOT
from car_env import Car

class Teacher:
    def __init__(self,env):
        self.env=env
        self.target=t.zeros(env.n,2,device=env.device)
        self.integral=t.zeros_like(self.target)
        self.speed=t.zeros_like(self.target[:,0])
        self.sign=self.speed.clone()
        self.active=self.speed.bool()

    def reset(self,mask):
        e=self.env
        z=e.est
        self.target=t.where(mask[:,None],z[:,[7,4]],self.target)
        self.integral=t.where(mask[:,None],0,self.integral)
        self.speed=t.where(mask,0,self.speed)
        self.active=self.active&~mask

    def policy(self):
        e=self.env
        z=e.est
        vg,wg=e.cmd.T
        tilt,rate=z[:,0],z[:,1]
        heading,yr,v,pos=z[:,4:8].T
        move=vg!=0
        self.active|=move
        self.sign=t.where(move,v,self.sign)
        self.target[:,0]=t.where(move,self.target[:,0]+vg*e.dt,t.where(self.active,pos,self.target[:,0]))
        self.active&=move|((v.abs()>=.03)&(v*self.sign>0))
        self.target[:,1]+=wg*e.dt
        dv=(vg-self.speed)/(.075+e.dt)
        self.speed+=dv*e.dt
        track=(self.speed+.20*dv.clamp(-.40,.40)).clamp(-.9,.9)
        x=pos-self.target[:,0]; y=heading-self.target[:,1];y=t.atan2(y.sin(),y.cos())
        common=-.5*(-19.8166654*x-20.6545678*(v-track)-25.2785753*(tilt+.0015642)
                      -2.18492532*rate+6.00280605*self.integral[:,0])
        yaw=-.5*(11.5096077*y+2.08049614*(yr-wg)-1.26071747*self.integral[:,1])
        us=common.clamp(-4,4)
        ud=t.minimum(t.maximum(yaw,-4+us.abs()),4-us.abs())
        self.integral[:,0]=(self.integral[:,0]-e.dt*x*(common.abs()<=4)).clamp(-.3,.3)
        self.integral[:,1]=(self.integral[:,1]-e.dt*y*(yaw.abs()<=4-us.abs())).clamp(-.5,.5)
        return t.column_stack((us-ud,us+ud))*.25

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--width",type=int,default=128)
    p.add_argument("--history",type=int,default=2)
    p.add_argument("--name",default="teacher128")
    a=p.parse_args()
    t.manual_seed(51004)
    e=Car(384,"cuda",.005,a.history)
    e.progress=.85
    h=Teacher(e)
    h.reset(t.ones(e.n,dtype=t.bool,device="cuda"))
    m=Net(e.dims,e.critic_dims,a.width,.1).cuda()
    o=t.optim.Adam(m.actor.parameters(),lr=.0008,fused=True)
    xx=[];yy=[]
    dest=ROOT/"models"/a.name
    dest.mkdir(exist_ok=True,parents=True)
    for phase in range(4):
        with t.no_grad():
            ob,_=e.observe(True)
            failures=0
            for i in range(1000):
                y=h.policy()
                if i%4==0:
                    xx.append(ob.clone());yy.append(y.clone())
                coin=e.rand(e.n,1)<(0,.15,.38,.65)[phase]
                x=t.where(coin,m.actor(ob).tanh(),y)
                x=(x+.018*t.randn_like(x)).clamp(-1,1)
                _,f,to,ob,_,_=e.step(x)
                failures+=int(f.sum()) if i%20==0 else 0
                e.reset(f|to);h.reset(f|to);e.commands(f|to)
                ob,_=e.observe()
        vx,vy=t.cat(xx),t.cat(yy)
        for _ in range(8):
            for part in t.randperm(len(vx),device="cuda").split(4096):
                v=(m.actor(vx[part]).tanh()-vy[part]).square().mean()
                o.zero_grad()
                v.backward();o.step()
        with (dest/"imitation.csv").open("a",newline="") as f:
            csv.writer(f).writerow([phase,len(vx),float(v),failures])
        np.savez(dest/"init.npz",**{f"{j}{i}":getattr(l,k).detach().cpu().numpy()
            for i,l in enumerate(m.actor[::2]) for j,k in (("w","weight"),("b","bias"))})
        print(phase,len(vx),float(v),failures,flush=True)
if __name__=="__main__":main()
