import argparse,csv,ctypes as ct,json,os,subprocess
from pathlib import Path
import numpy as np
import torch as t
from plant import ROOT,StageCar,LEGACY
from tasks import TEST,VALID,SCREEN,SWEEP,STRESS,TRANSFER,command
from metrics import score
from train import Policy
from ppo import Net

class Reference:
    def __init__(self,n,retuned=False,dob=True):
        source=Path(os.getenv("FOCBAL_REPO",str(ROOT.parents[1])))/"esp32/balance_car/user_lib"
        out=ROOT/"runs"/"reference.so"
        # Different evaluation processes use the same immutable compiled bridge.
        temp=out.with_suffix(f".{os.getpid()}.so")
        out.parent.mkdir(exist_ok=True)
        local=ROOT/"code/baseline_v2.cpp"
        if not out.exists() or out.stat().st_mtime<local.stat().st_mtime:
            subprocess.run(["c++","-O3","-shared","-fPIC","-std=c++17",
                f"-I{source/'controller'}",f"-I{source/'hw'}",str(source/"controller/balance_control.cpp"),
                str(local),"-o",str(temp)],check=True)
            temp.replace(out)
        b=self.b=ct.CDLL(str(out))
        vector=np.ctypeslib.ndpointer(dtype=np.float32,ndim=1,flags="C_CONTIGUOUS")
        b.baseline_new.restype=ct.c_void_p
        b.baseline_reset.argtypes=[ct.c_void_p]
        b.baseline_free.argtypes=[ct.c_void_p]
        b.baseline_step.argtypes=[ct.c_void_p,vector,vector,vector,vector,ct.c_float,ct.c_int,
                                 ct.c_void_p,ct.c_void_p,vector]
        b.baseline_step.restype=None
        self.state=[b.baseline_new() for _ in range(n)]
        self.dob=dob
        self.g=None
        if retuned:
            self.g=np.loadtxt(LEGACY.parent/"runs"/"retuned_payload_with_trim.csv",
                              delimiter=",",dtype=np.float32)
    def run(self,e):
        x=e.est.numpy()
        wheel=np.ascontiguousarray(e.wheel_obs.numpy())
        a=np.empty((e.n,2),np.float32)
        g=self.g.ctypes.data if self.g is not None and e.task.variant=="payload" else None
        for i,s in enumerate(self.state):
            target=None
            if e.task.kind=="position":
                ref=np.array([e.goal[i,0],e.goal[i,1]],np.float32)
                target=ref.ctypes.data
            self.b.baseline_step(s,x[i],wheel[i],e.actual[i].numpy(),e.cmd[i].numpy(),
                                 e.dt,int(self.dob),g,target,a[i])
        return t.from_numpy(a*.25)
    def reset(self,mask):
        for i,z in enumerate(mask):
            if z:self.b.baseline_reset(self.state[i])
    def close(self):
        for s in self.state:self.b.baseline_free(s)

@t.no_grad()
def collect(model,name,task,n,seed,mode):
    t.manual_seed(seed)
    history=0
    if model:
        if model.suffix==".npz":
            weights=np.load(model);history=weights["w0"].shape[1]//16-1
        else:
            payload=t.load(model,map_location="cpu",weights_only=False)
            cfg=payload["args"];history=cfg["history"]
    e=StageCar(n,"cpu",history,task)
    base=None;hidden=None
    if model:
        if model.suffix==".npz":
            weights={k:t.as_tensor(weights[k],dtype=t.float32) for k in weights.files}
            def act(x):
                for i in range(3):
                    x=x@weights[f"w{i}"].T+weights[f"b{i}"]
                    if i<2:x=x.relu()
                return x.tanh()
        elif "model" in payload:
            with t.random.fork_rng(devices=[]):
                net=Policy(e.dims,e.critic_dims,cfg["width"],cfg["arch"],cfg["std"])
            net.load_state_dict(payload["model"])
            hidden=net.state(n,"cpu")
            def act(x):
                nonlocal hidden
                mu,hidden=net.step(x,hidden)
                return mu.tanh()
        else:
            with t.random.fork_rng(devices=[]):
                net=Net(e.dims,e.critic_dims,cfg["width"],cfg["std"],cfg.get("arch","mlp"))
            net.load_state_dict(payload["params"])
            def act(x):return net.actor(x).tanh()
    else:base=Reference(n,mode=="retuned",mode!="nodob")
    obs,_=e.observe(True)
    data=[]
    for tick in range(e.horizon):
        if hidden is not None and (mode=="forget" or (mode=="reset_mid" and tick==round(3.1/e.dt))):
            hidden.zero_()
        a=base.run(e) if base else act(obs)
        _,f,_,obs,_,record=e.step(a)
        data.append(record.clone())
        e.reset(f);e.commands(f);obs,_=e.observe()
        if hidden is not None:hidden=h_reset(hidden,f)
        if base:base.reset(f)
    if base:base.close()
    full=t.stack(data).transpose(0,1).numpy()
    for r in full:
        ix=np.flatnonzero(r[:,12]>.5)
        if len(ix):r[ix[0]+1:]=np.nan
    return full

def h_reset(h,fail):
    return h*(~fail)[:,None]

def main():
    p=argparse.ArgumentParser()
    p.add_argument("--name",required=True);p.add_argument("--model",type=Path)
    p.add_argument("--n",type=int,default=8)
    p.add_argument("--split",choices=("test","valid","screen","sweep","stress","transfer"),default="test")
    p.add_argument("--mode",choices=("dob","nodob","retuned","still","weak","forget","reset_mid"),default="dob")
    p.add_argument("--case",nargs="+")
    p.add_argument("--no-traces",action="store_true")
    opt=p.parse_args()
    t.set_num_threads(1)
    suite={"valid":VALID,"screen":SCREEN,"test":TEST,"sweep":SWEEP,"stress":STRESS,"transfer":TRANSFER}[opt.split]
    selected=set(opt.case or [s.name for s in suite])
    base_seed={"test":628011,"valid":437681,"screen":437681,"sweep":853102,"stress":911407,"transfer":701781}[opt.split]
    rows=[];data={}
    for j,task in enumerate(suite):
        if task.name not in selected:continue
        seed=base_seed+j
        if opt.mode in ("still","weak"):
            n=round(task.duration/.005)
            x=command(task,np.arange(n)*.005)
            trace=np.zeros((1,n,32),np.float32)
            trace[0,:,0]=x[:,0];trace[0,:,2]=x[:,1]
            if task.kind=="recovery":trace[0,:,4]=task.tilt
            if opt.mode=="weak":
                trace[0,:,1]=.20*x[:,0];trace[0,:,3]=.20*x[:,1]
                trace[0,:,14]=np.cumsum(trace[0,:,1])*.005
                trace[0,:,6]=np.cumsum(trace[0,:,3])*.005
        else:
            trace=collect(opt.model,opt.name,task,opt.n,seed,opt.mode)
        stat=[dict(method=opt.name,split=opt.split,case=task.name,kind=task.kind,tier=task.tier,
                   repeats=i,seed=seed,**score(x,task,.005)) for i,x in enumerate(trace)]
        print(opt.name,task.name,sum(int(s["survived"]) for s in stat),sum(int(s["passed"]) for s in stat),len(stat),flush=True)
        rows.extend(stat)
        if not opt.no_traces:data[task.name]=trace
    dest=ROOT/"runs";dest.mkdir(exist_ok=True)
    with (dest/f"{opt.name}.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    if data:np.savez_compressed(dest/f"{opt.name}.npz",dt=.005,**data)
    (dest/f"{opt.name}.json").write_text(json.dumps(vars(opt),default=str,indent=2))

if __name__=="__main__":main()
