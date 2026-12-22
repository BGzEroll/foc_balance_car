import ctypes as ct
from pathlib import Path
import os
import subprocess
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
REPO=Path(os.getenv('FOCBAL_REPO',str(ROOT.parents[1])))
ctrl=REPO/"esp32/balance_car/user_lib/controller"
hw=ctrl.parent/"hw"

class Baseline:
    def __init__(self,n,dob=True,path=None,gain=None):
        if path is None:
            path=ROOT/"runs/libbaseline.so"
            path.parent.mkdir(exist_ok=True,parents=True)
            if not path.exists(): subprocess.run(["c++","-O3","-shared","-fPIC","-std=c++17",f"-I{ctrl}",f"-I{hw}",
                            str(ctrl/"balance_control.cpp"),str(ROOT/"code/baseline.cpp"),"-o",str(path)],check=True)
        self.lib=ct.CDLL(str(path))
        vec=np.ctypeslib.ndpointer(dtype=np.float32,ndim=1,flags="C_CONTIGUOUS")
        self.lib.baseline_new.restype=ct.c_void_p
        self.lib.baseline_reset.argtypes=[ct.c_void_p]
        self.lib.baseline_free.argtypes=[ct.c_void_p]
        self.lib.baseline_step.argtypes=[ct.c_void_p,vec,vec,vec,vec,ct.c_float,ct.c_int,ct.c_void_p,vec]
        self.lib.baseline_step.restype=None
        self.states=[self.lib.baseline_new() for _ in range(n)]
        self.dob=dob
        self.gain=np.asarray(gain,np.float32) if gain is not None else None
        if self.gain is not None and len(self.gain)==8:
            self.gain=np.append(self.gain,np.float32(-.001564208089))

    def reset(self,where):
        for j,m in enumerate(where):
            if m:self.lib.baseline_reset(self.states[j])

    def step(self,env):
        z=env.est.detach().numpy()
        w=np.ascontiguousarray(env.q[:,7:9].numpy())
        iq=np.ascontiguousarray(env.actual.numpy())
        cmd=np.ascontiguousarray(env.cmd.numpy())
        out=np.empty((len(w),2),np.float32)
        for i,s in enumerate(self.states):
            self.lib.baseline_step(s,z[i],w[i],iq[i],cmd[i],env.dt,int(self.dob),
                                   None if self.gain is None else self.gain.ctypes.data,out[i])
        return out/4
