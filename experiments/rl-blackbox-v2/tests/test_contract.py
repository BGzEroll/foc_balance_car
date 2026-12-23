import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
import torch as t
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"code"))
from metrics import score
from tasks import TEST,command
from train import Policy
from evaluate import collect
from tasks import Task

for a in TEST:
    n=round(a.duration/.005)
    z=np.zeros((n,32))
    raw=command(a,np.arange(n)*.005)
    z[:,0]=raw[:,0];z[:,2]=raw[:,1]
    if a.kind=="recovery":z[:,4]=a.tilt
    assert score(z,a,.005)["passed"]==int(a.kind=="static"),a.name
    z[:,1]=.20*z[:,0]
    z[:,3]=.20*z[:,2]
    z[:,14]=np.cumsum(z[:,1])*.005
    assert score(z,a,.005)["passed"]==int(a.kind=="static"),a.name
# A perfect course covers all ordered physical regions, and last-contact-free but
# truncated course traces must fail independently of tracking.
course=next(a for a in TEST if a.kind=="course")
z=np.zeros((2000,32));cmd=command(course,np.arange(2000)*.005)
z[:,0]=z[:,1]=cmd[:,0];z[:,14]=np.cumsum(z[:,1])*.005
assert score(z,course,.005)["passed"]
assert not score(z[:500],course,.005)["passed"]
# Streaming inference equality to the optimization sequence, including two
# asynchronous episode boundaries and an initial state carried from elsewhere.
t.manual_seed(121)
m=Policy(16,26,24,"gru")
x=t.randn(14,3,16);h=t.randn(3,24);done=t.zeros(14,3,dtype=t.bool)
done[3,0]=True;done[9,1:]=True
actual,_=m.sequence(x,h,done)
reference=[]
for u,d in zip(x,done):
    y,h=m.step(u,h)
    reference.append(y);h=h*(~d)[:,None]
t.testing.assert_close(actual,t.stack(reference))
assert not t.allclose(m.step(x[2],m.state(3,"cpu"))[0],actual[2])

# Loading equivalent NPZ and Torch Actor weights must leave sensor draws aligned.
with TemporaryDirectory() as tmp:
    folder=Path(tmp)
    mlp=Policy(16,26,12,"mlp")
    with t.no_grad():mlp.actor[-1].weight.mul_(20)
    params={f"{key}{i}":getattr(layer,attr).detach().numpy()
            for i,layer in enumerate(mlp.actor[::2]) for key,attr in (("w","weight"),("b","bias"))}
    np.savez(folder/"weights.npz",**params)
    t.save(dict(model=mlp.state_dict(),args=dict(history=0,width=12,arch="mlp",std=.16)),folder/"weights.pt")
    task=Task("rng_contract","static",duration=.16)
    first=collect(folder/"weights.npz","same",task,2,954,"dob")
    second=collect(folder/"weights.pt","same",task,2,954,"dob")
    np.testing.assert_allclose(first,second,rtol=2e-5,atol=2e-6)
print("Stationary and 20%-gain rejections, ordered course, recurrent reset and common sensor draws passed.")
