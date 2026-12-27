"""单张 CUDA Graph 覆盖 5 ms，按完整回合保留隐藏状态，更新按连续块回传。"""
import os,sys,math,time
from pathlib import Path
import numpy as np
import torch as th
import torch.nn.functional as F
import mujoco as mj
import mujoco_warp as mw
import warp as wp
from learner import create,reward,update
from commands import sequence,counts
from objects import nominal,domain
name,root,seed,n,iters=sys.argv[1:6]
seed,n,iters=map(int,(seed,n,iters))
h=int(os.getenv('HIDDEN',32));w=32 if h else 64
mirror=int(os.getenv('MIRROR',1));mode=int(os.getenv('MODE',0))
dr=int(os.getenv('DR',1));rev=int(os.getenv('REV',0))
lr=float(os.getenv('LR','.00012'))
th.set_num_threads(1);th.manual_seed(seed);th.backends.cuda.matmul.allow_tf32=False
th.backends.cudnn.allow_tf32=False
dev='cuda'
wp.init();wp.set_device('cuda:0')
m=mj.MjModel.from_xml_path('fitted.xml');m.opt.iterations=18;m.opt.gravity[2]=-9.81
model=mw.put_model(m,batch_sizes={'geom_friction':n})
d=mw.make_data(m,nworld=n,nconmax=26,njmax=108)
q,v,ctrl,warm,force=[wp.to_torch(x) for x in (d.qpos,d.qvel,d.ctrl,d.qacc_warmstart,d.xfrc_applied)]
fr=wp.to_torch(model.geom_friction)
dest=Path(name);dest.mkdir(exist_ok=True)
rng=np.random.default_rng(seed)
def zeros(*size):return th.zeros(size,device=dev)
def gpu(x):return th.as_tensor(x,device=dev,dtype=th.float32)
def sense():
    a,b,y,z=q[:,3:7].T
    p=th.asin((2*(a*y-z*b)).clamp(-1,1))
    roll=th.atan2(2*(a*b+y*z),1-2*(b*b+y*y));cr,sr=roll.cos(),roll.sin()
    yaw=th.atan2(2*(a*z+b*y),1-2*(z*z+y*y))
    return th.stack((p,cr*v[:,4]-sr*v[:,5],(sr*p.cos()).clamp(-1,1).asin(),v[:,3],yaw,(sr*v[:,4]+cr*v[:,5])/p.cos().clamp_min(.2)),1)

bundle=create(h,w,mirror,np.load(root),dev,lr)
net,critic,opt=bundle
obs=zeros(n,16);row=zeros(n,45);actions=zeros(n,7);params=zeros(n,36)
hidden=zeros(n,2*h)
delayed=zeros(n,6)
ref,yref,age,alive,captured,p0,distance=[zeros(n) for _ in range(7)]
iq,prev,z1,z2,dist,last,target=[zeros(n,2) for _ in range(7)]
states={}
def initial(angle):
    if angle not in states:
        cpu=mj.MjData(m)
        cpu.qpos[2]=.03245;cpu.qpos[3]=math.cos(angle*.5);cpu.qpos[5]=math.sin(angle*.5)
        if abs(angle)>.9:
            m.geom_friction[0,0]=.68
            mj.mj_step(m,cpu,nstep=180)
        cpu.qvel[4]=0
        states[angle]=(cpu.qpos.copy(),cpu.qvel.copy(),cpu.qacc_warmstart.copy())
    return states[angle]

def reset(c):
    params.copy_(gpu(c));fr[:,0,0]=params[:,2]
    for x in (force,ctrl,actions,hidden,age,yref,iq,prev,z1,z2,dist,last,target,row,distance):x.zero_()
    init=[initial(float(a)) for a in c[:,0]]
    for a,values in zip([q,v,warm],zip(*init)):a.copy_(gpu(np.stack(values)))
    v[:,4]=params[:,1]
    delayed.copy_(sense());p0.copy_(delayed[:,0]+params[:,7]+params[:,21])
    ref.copy_(.0325*(q[:,7:9].mean(1)+p0));yref.copy_(delayed[:,4])
    captured.copy_(p0.abs()<=.9);alive.fill_(1)

def forward(x):
    if mirror:x=th.cat((x,x*net.flip))
    z=net.enc(x).tanh()
    if h:
        old=th.cat(hidden.chunk(2,1)) if mirror else hidden[:,:h]
        r,b,t=F.linear(x,net.core.weight_ih_l0,net.core.bias_ih_l0).chunk(3,1)
        rr,bb,tt=F.linear(old,net.core.weight_hh_l0,net.core.bias_hh_l0).chunk(3,1)
        f=(t+(r+rr).sigmoid()*tt).tanh()
        y=f+(b+bb).sigmoid()*(old-f)
        if mirror:hidden.copy_(th.cat(y.chunk(2),1))
        else:hidden[:,:h].copy_(y)
    else:y=net.core(z).tanh()
    z=net.short(x)+net.head(th.cat((z,y),1))
    if not mirror:return z
    a,b=z.chunk(2)
    return (a-b)*.5

def step():
    c=params;f,w=actions[:,0],actions[:,1]
    true=sense()
    seconds=age*.005
    change=(c[:,18]>0)&(age>=1600)
    since=(seconds-8).clamp_min(0)
    p=delayed[:,0]+c[:,21]+c[:,7]*th.exp(-(seconds-.004).clamp_min(0)/c[:,16].clamp_min(.001))
    rate=delayed[:,1]+c[:,33]*iq.abs().sum(1)*(.19*age*5).sin()
    voltage=th.where(change,(8.19-.31*since).clamp_min(6.3),c[:,11])
    kt=th.where(change,.72+.28*(-.22*since).exp(),1.)*c[:,3]
    left=th.where(change,.67*c[:,3]/kt,1.)*c[:,4]
    yaw=delayed[:,4];yr=delayed[:,5]
    vtrue=v[:,0]*true[:,4].cos()+v[:,1]*true[:,4].sin()
    wl=v[:,6]+c[:,30]*(.355*age+c[:,10]).sin()
    wr=v[:,7]+c[:,30]*(.335*age+c[:,29]).sin()
    speed=.0325*((wl+wr)*.5+rate)
    angles=q[:,7:9]
    angles=th.where(c[:,20:21].bool(),th.round(angles*(4096/(2*math.pi)))*(2*math.pi/4096),angles)
    x=.0325*(angles.mean(1)+p)
    if mode==1:ref.add_(.005*f)
    else:ref.copy_(th.where(f!=0,x,ref))
    yref.add_(.005*w)
    obs.copy_(th.stack([10*p.sin(),rate*.8,3*speed,3*f,(ref-x)*(0 if mode==2 else 6),.65*yr,.65*w,(yref-yaw).sin()*(0 if mode==2 else 2),.04*(wr-wl),.125*iq.sum(1),.125*(iq[:,1]-iq[:,0]),.125*last.sum(1),.125*(last[:,1]-last[:,0]),.5*dist.sum(1),.5*(dist[:,1]-dist[:,0]),(voltage-7.6)*.4],1).clamp(-5,5))
    logits=forward(obs)
    common,diff=(logits+actions[:,2:4]).T
    raw=4*th.tanh(th.stack([common-diff,common+diff],1))
    u=(raw+actions[:,4:6]).clamp(-4,4)
    captured.copy_(th.maximum(captured,((p.abs()<.21)&(rate.abs()<3.5)).float()))
    fail=(captured==0)&((p.abs()>1.25)|(age>220)|((age>90)&(p.abs()>p0.abs()-.1)))
    fallen=(captured>0)&(p.cos()*(delayed[:,2]+c[:,15]).cos()<math.cos(1.5009831567))
    row[:,:21].copy_(th.column_stack((seconds,f,w,p,rate,yaw,yr,x,speed,wl,wr,u,iq,dist,distance,vtrue,true[:,0],true[:,5])))
    row[:,22]=captured;row[:,24:26]=target;row[:,28]=fail;row[:,29]=fallen;row[:,32]=voltage
    row[:,33:35]=logits;row[:,35:37]=raw
    alive.mul_(~(fallen|fail))
    force[:,1,0]=actions[:,6]+c[:,22]+c[:,12]*((seconds>=c[:,13])&(seconds<c[:,13]+.04))
    lag=th.where(change,5+3*(17.1*since).sin()*(4.2*since).cos(),c[:,5])
    tau=th.where(change,1.8,c[:,25]).unsqueeze(1)
    for j in range(5):
        om=v[:,6:8]
        residual=(om-prev)*(1000/440)-iq
        prev.copy_(om)
        alpha=.0062831853*(25+40*(om.abs()*2).clamp_max(1));k=alpha/(1+alpha)
        z1.add_(k*(residual-z1));z2.add_(k*(z1-z2));dist.add_(k*(z2-dist))
        cap=.48*voltage[:,None]
        mean=0
        # 在线训练用至多一拍的命令延迟，独立 CPU 评估有完整队列。
        frac=(lag-j).clamp(0,1)[:,None]
        for command,span in [(last,frac),(u,1-frac)]:
            req=th.where(command==0,command,command+(-.65*dist).clamp(-.24,.24))
            req=th.minimum(th.maximum(req,(-cap-.00788*om)/.09),(cap-.00788*om)/.09).clamp(-6,6)
            nxt=req+(iq-req)*th.exp(-span/tau)
            mean=mean+req*span+(iq-nxt)*tau
            iq.copy_(nxt);target.copy_(th.where(span>0,req,target))
        arg=c[:,27:29]*q[:,7:9]+th.stack((c[:,10],c[:,29]),1)
        cog=c[:,8,None]*(.13*arg.sin()+.08*(2*arg+.65).sin()+.035*(6*arg).sin())
        slide=(8*om).tanh()
        friction=(c[:,9,None]*(1+c[:,32,None]*slide)+c[:,31,None]*(-2*om.abs()).exp())*slide
        effort=mean*kt[:,None];effort[:,0].mul_(left)
        ctrl.copy_(.0118141906*(effort-cog-friction-.001*om)*alive[:,None])
        mw.step(model,d)
        if j==0:delayed.copy_(sense())
    last.copy_(u);age.add_(1);distance.add_(.005*vtrue)

stream=th.cuda.Stream()
def draw(level,j,length):
    scenes=32
    specs=np.empty((n,36),'f')
    for i in range(n):
        c=domain(np.random.default_rng(seed*100000+j*n+i),min(dr,level+1))
        c[0]=[1.071,-.961,0,.04,-.04,.18,-.18,0][i%8]
        c[1]=rng.uniform(-.15,.15) if i%8>=2 else 0
        c[6]=4;c[26]=1
        if length>1600 and i%6==0:c[18]=1
        specs[i]=c
    cmds=np.stack([sequence(rng,(k+j)%16,level,length) for k in range(scenes)],1)
    cmds[:240,np.arange(scenes)%8<2,:2]=0
    return specs,cmds

def train():
    init=np.tile(nominal(),(n,1));reset(init)
    with th.no_grad():step()
    th.cuda.synchronize()
    graph=th.cuda.CUDAGraph()
    with th.cuda.graph(graph,stream=stream),th.no_grad():
        wp.capture_begin(external=True);step();wp.capture_end()
    first=steps=slots=0;elapsed=0;stats=np.zeros((4,2,12),'i8')
    if '--resume' in sys.argv:
        ck=th.load(dest/'latest.pt',map_location=dev,weights_only=False)
        for mod,state in zip(bundle,ck['bundle']):mod.load_state_dict(state)
        first,steps,slots,elapsed,stats,rng.bit_generator.state=ck['progress']
        th.cuda.set_rng_state(ck['cuda'].cpu())
    print('ready',name,'batch',n,flush=True)
    start=time.monotonic()
    for j in range(first,iters):
        level=min(3,int(os.getenv('BASE',0))+j//12)
        length=int(os.getenv('LENGTH',384))
        specs,commands=draw(level,j,length)
        if j%10==0:np.savez_compressed(dest/f"world{j:03}.npz",c=specs,commands=commands)
        std=gpu([.043,.023])*(.78 if level>=2 else 1)
        noise=th.randn(length,n,2,device=dev)*std
        cmd=gpu(commands)
        x=zeros(length+1,n,16);y=zeros(length,n,45);states=zeros(length,n,h*2);mask=zeros(length+1,n)
        reset(specs)
        th.cuda.synchronize();begin=time.monotonic()
        for i in range(length+1):
            actions.copy_(cmd[min(length-1,i)].repeat(n//32,1))
            if i<length:actions[:,2:4].copy_(noise[i]);states[i].copy_(hidden)
            mask[i].copy_(alive)
            graph.replay()
            x[i].copy_(obs)
            if i<length:y[i].copy_(row)
        th.cuda.synchronize();sim_s=time.monotonic()-begin
        overflow=int(wp.to_torch(d.overflow).max())
        if overflow or not th.isfinite(y).all():raise RuntimeError(('overflow or nonfinite',overflow))
        valid=mask[:-1].T.bool();term=valid&~mask[1:].T.bool()
        y=y.transpose(0,1)
        rew=reward(y,rev)-3*term
        actual=int(valid.sum());steps+=actual;slots+=length*n
        a=counts(commands.reshape(-1,7))*(n//32)
        mult=valid.reshape(n//32,32,length).sum(0).T.cpu().numpy()
        b=counts(np.repeat(commands.reshape(-1,7),mult.ravel(),axis=0))
        stats[level,0]+=a;stats[level,1]+=b
        before=time.monotonic()
        loss=update(bundle,x.transpose(0,1),y[:,:,33:35],noise.transpose(0,1),states.transpose(0,1),rew,term,valid,std,64,192,3)
        th.cuda.synchronize();update_s=time.monotonic()-before
        elapsed_s=time.monotonic()-start+elapsed
        p=net.array();np.save(dest/f'g{j+1:03}.npy',p)
        th.save(dict(bundle=[v.state_dict() for v in bundle],cuda=th.cuda.get_rng_state(),progress=(j+1,steps,slots,elapsed_s,stats,rng.bit_generator.state)),dest/'next.pt')
        (dest/'next.pt').replace(dest/'latest.pt')
        np.save(dest/'stats.npy',stats)
        print(name,j+1,level,steps,slots,round(elapsed_s,2),round(sim_s,3),round(update_s,3),round(float(rew[valid].mean())*200,3),int(term.sum()),overflow,int(th.cuda.max_memory_allocated()/2**20),round(loss,4),flush=True)
with th.cuda.stream(stream),wp.ScopedStream(wp.stream_from_torch(stream)):train()
