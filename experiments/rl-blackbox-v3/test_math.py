"""Regression checks for recurrent resets, common random draws and SAC return boundaries."""
import math

import torch
from models import Actor,gaussian_kl,inherit_actor
from sac_v3 import multi_step
from world import World, gravity


def run():
    torch.manual_seed(1771)
    torch.set_num_threads(1)
    q=torch.zeros((2,9))
    pitch=math.radians(103)
    q[:,3]=math.cos(pitch/2);q[:,5]=math.sin(pitch/2)
    torch.testing.assert_close(gravity(q)[0],torch.tensor([math.sin(pitch),0.,math.cos(pitch)]))
    a=Actor(19,12,"gru",symmetric=True,identify=True)
    x=torch.randn((7,8,19));h=torch.randn((8,24))
    mask=torch.zeros((7,8),dtype=torch.bool);mask[2,::2]=True
    mu,_,latent=a.sequence(x,h,mask)
    result=[]
    for ob,end in zip(x,mask):
        sample,_,h=a(ob,h)
        result.append(sample)
        h=h*(~end)[:,None]
    torch.testing.assert_close(mu,torch.stack(result))
    assert latent.shape==(7,8,4)
    m=Actor(19,16)
    m.neutralize_command_columns()
    obs=torch.zeros((3,19))
    another=obs.clone();another[:,11]=.3;another[:,18]=-.3;another[:,12]=.55
    torch.testing.assert_close(m(obs)[0],m(another)[0])
    torch.testing.assert_close(gaussian_kl(mu,mu*0.,mu,mu*0.),torch.zeros((7,8)))
    parent=Actor(19,8,symmetric=True)
    child=Actor(19,16,"gru",symmetric=True,identify=True)
    inherit_actor(child,{"actor":parent.state_dict(),"config":{"symmetric":True}})
    torch.testing.assert_close(child(x[0],child.state(8,"cpu"))[0],parent(x[0])[0])
    items=[]
    for i in range(3):
        z=torch.zeros(4,1)
        r=torch.full((4,),float(i+1))
        f=torch.tensor([i==1,False,False,False]);to=torch.tensor([False,i==1,False,False])
        fault=torch.tensor([False,False,i==1,False])
        items.append((z,z,z,r,f,to,fault,torch.full_like(z,i+1),torch.full_like(z,i+1)))
    _,_,_,r,d,valid,end,_=multi_step(items,.9)
    torch.testing.assert_close(r,torch.tensor([2.8,2.8,5.23,5.23]))
    torch.testing.assert_close(d,torch.tensor([0.,.81,.729,.729]))
    torch.testing.assert_close(end[:,0],torch.tensor([2.,2.,3.,3.]))
    assert valid.tolist()==[True,True,False,True]
    w=World(8,"cpu",8121,hz=100,level=1,common_trials=2)
    torch.testing.assert_close(w.param[:2],w.param[4:6])
    print("Gravity, recurrent state, command-column transfer, KL, and terminal/timeout n-step passed.")


if __name__=="__main__":
    run()
