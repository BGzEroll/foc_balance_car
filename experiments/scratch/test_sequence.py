from world import run,nominal,out,np
from learner import Actor,th,gae
from commands import sequence
import io
th.set_num_threads(1)
r=np.random.default_rng(901)
for name,h,w in [('g1',32,32),('m1',0,64)]:
 p=np.load(out/name/'warm.npy')
 net=Actor(h,w,1);net.load(p)
 c=nominal()
 u=sequence(r,11,1,2048);u[:,2:4]=r.normal(0,.02,(len(u),2))
 y,x,s=run(p,c,u,h,w)
 assert len(y)==len(u)
 with th.no_grad():
    a=net(th.tensor(x)[None],th.tensor(s[:1]))[0]
    b=net(th.tensor(x).view(32,64,16),th.tensor(s[::64])).view(-1,2)
    print(name,'logits',abs(a.numpy()-y[:,33:35]).max(),'split',abs(a-b).max().item())
    assert th.allclose(a,b,atol=2e-6)
    assert abs(a.numpy()-y[:,33:35]).max()<2e-6
    assert np.allclose(x[1:,11],.125*(y[:-1,11]+y[:-1,12]))
    assert not s[0].any()
    other=nominal();other[0]=-.96
    run(p,other,u,h,w)
    assert np.array_equal(y,run(p,c,u,h,w)[0])
    perm=th.randperm(32)
    assert th.allclose(net(th.tensor(x).view(32,64,16)[perm],th.tensor(s[::64])[perm]),b.view(32,64,2)[perm],atol=1e-6)
    f=io.BytesIO();th.save(net.state_dict(),f);f.seek(0)
    n=Actor(h,w,1);n.load_state_dict(th.load(f,weights_only=True))
    assert th.equal(a,n(th.tensor(x)[None],th.tensor(s[:1]))[0])
    print(name,'endstate',np.linalg.norm(s[-1]),'trajectory exact')
r=th.ones(2,3);v=th.zeros(2,4);v[:,-1]=2
d=th.tensor([[False,False,True],[False,False,False]])
assert th.equal(gae(r,v,d,1,1),th.tensor([[3.,2.,1.],[5.,4.,3.]]))
