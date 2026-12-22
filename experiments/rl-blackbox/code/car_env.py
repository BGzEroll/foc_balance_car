"""Free-base 3D current-controlled MuJoCo plant. CUDA path batches MJWarp worlds."""
from pathlib import Path
import csv
import math
import os
import xml.etree.ElementTree as ET
import numpy as np
import torch as t
import mujoco as mj

ROOT=Path(__file__).resolve().parents[1]
REPO=Path(os.getenv('FOCBAL_REPO',str(ROOT.parents[1])))
PROJECT_XML=REPO/"模型/仿真模型/MuJoCo/balance_car.xml"
R=.0325
TRACK=.1325364
KT=1.5*60/(2*math.pi*math.sqrt(3)*700)
CASES=("static","step","sine","reversal","brake","yaw","combined","position",
       "impulse","payload","latency","slope","slip","bumps","course","long","recovery",
       "high_speed","coupled_limit","support_angle")
SCALES=[.12,.30,.16,2,.65,1.6,.20,2,1.5,4,4,.35,1.7,1.5,1,1]

def model_xml(variant="flat", visualization=False):
    src=Path(os.getenv("FOCBAL_MODEL",str(PROJECT_XML)))
    root=ET.parse(src).getroot()
    if visualization:
        src=root.find("compiler")
        base=Path(os.getenv("FOCBAL_MODEL",str(PROJECT_XML))).parent
        src.set("meshdir",str((base/"meshes").resolve()))
    else:
        root.remove(root.find("asset"))
        for body in root.findall(".//body"):
            for geom in body.findall("geom"):
                if geom.get("type")=="mesh":body.remove(geom)
    world=root.find("worldbody")
    ground=world.find("geom")
    ground.set("priority","2")
    if variant in ("slope","grade_up","grade_down"):
        grade={"slope":-0.0872665,"grade_up":-.051,"grade_down":.058}[variant]
        ground.set("euler",f"0 {grade} 0")
    if variant=="grip_train":
        ground.set("friction",".38 .004 .0001")
    if variant=="slip":
        ground.set("friction",".26 .003 .0001")
    if variant=="bumps":
        for index,x in enumerate((.18,.39,.62,.82)):
            ET.SubElement(world,"geom",name=f"bump{index}",type="box",pos=f"{x} 0 0.001",
                          size=".014 .32 .0015",rgba=".69 .31 .12 1")
    if variant=="course":
        for index,(x,z,yrotation,mu,size) in enumerate(((.31,.003,-.0524,.8,.14),
             (.60,.010,0,.85,.16),(.88,.003,.055,.8,.13),(1.20,.0004,0,.24,.17))):
            ET.SubElement(world,"geom",name=f"surface{index}",type="box",pos=f"{x} 0 {z}",
                          euler=f"0 {yrotation} 0",size=f"{size} .29 .002",priority="2",
                          friction=f"{mu} .003 .0001",rgba=".55 .34 .18 1" if mu>.3 else ".28 .56 .70 1")
    if variant in ("dr1","dr2","dr3"):
        j=int(variant[-1])-1
        inert=world.find("body/inertial")
        mass=(.247,.302,.312)[j]
        amount=mass/.2771
        inert.set("mass",str(mass))
        inert.set("pos",f"{(-.003,.002,.004)[j]} 0 {(.034,.038,.040)[j]}")
        inert.set("fullinertia", " ".join(str(float(v)*amount) for v in inert.get("fullinertia").split()))
        ground.set("friction",f"{(.63,.78,1.13)[j]} .005 .0001")
    if variant=="payload":
        torso=world.find("body")
        inertia=torso.find("inertial")
        inertia.set("mass",".347")
        inertia.set("pos",".005 0 .040")
        inertia.set("fullinertia",".00079 .00041 .00048 0 0 0")
    if visualization:
        ground.set("rgba",".39 .45 .49 1")
        for k in range(-8,25):
            ET.SubElement(world,"geom",name=f"marker{k+8}",type="box",
                          pos=f"{k*.10} -.24 .001",size=".002 .026 .001",
                          contype="0",conaffinity="0",rgba=".82 .87 .9 1")
        torso=world.find("body")
        ET.SubElement(torso,"geom",name="display_mark",type="box",pos=".019 0 .076",
                      size=".018 .026 .003",contype="0",conaffinity="0",rgba=".95 .71 .20 1")
        for geom in root.findall(".//geom"):
            if geom.get("name","").startswith("body_contact") or geom.get("name","").endswith("wheel_contact"):
                geom.set("rgba","0 0 0 0")
        world.find("light").set("diffuse",".85 .86 .9")
    return ET.tostring(root,encoding="unicode")

class Car:
    def __init__(self,n,device,dt,history=0,evaluation=False,scenario=0,variant=None,randomize=False,terrain=False,legacy_slope=False,identified=False):
        self.n,self.device,self.dt,self.history=n,device,dt,history
        self.evaluation,self.scenario=evaluation,scenario
        self.m=round(dt/.001)
        self.dims=16*(1+history)
        self.critic_dims=self.dims+10
        self.horizon=round((8 if evaluation else 5.5)/dt)
        self.progress=0.
        self.tracking=1.
        self.agile=False
        self.identified=identified
        self.domain_context=t.zeros(n,4,device=device)
        self.variant=variant or ({11:"slope",12:"slip",13:"bumps",14:"course",9:"payload"}.get(scenario,"flat") if evaluation else "flat")
        self.mj=mj.MjModel.from_xml_string(model_xml(self.variant))
        self.support_z=t.full((n,),R/(1-2*self.mj.geom_quat[0,2]**2)-.00010,
                              device=device,dtype=t.float32)
        if legacy_slope and self.variant=="slope":self.support_z.fill_(R+.01290)
        self.tensor=lambda x:t.as_tensor(x,dtype=t.float32,device=device)
        if device=="cpu":
            self.cpu=[mj.MjData(self.mj) for _ in range(n)]
            self.q=t.zeros((n,self.mj.nq));self.v=t.zeros((n,self.mj.nv))
            self.ctrl=t.zeros((n,2));self.external=t.zeros((n,self.mj.nbody,6))
            self.warm=t.zeros_like(self.v)
        else:
            global mw,wp
            import mujoco_warp as mw
            import warp as wp
            wp.init()
            if randomize and not evaluation:
                names=["dr1","dr2","dr3"]
                if terrain:names+=["grade_up","grade_down","grip_train"]
                models=[self.mj]+[mj.MjModel.from_xml_string(model_xml(name)) for name in names]
                keys=("body_mass","body_inertia","body_ipos","body_iquat","body_subtreemass",
                      "body_invweight0","dof_invweight0","geom_friction","geom_quat")
                self.wm=mw.put_model(self.mj,batch_sizes={key:n for key in keys})
                ind=np.arange(n)%len(models)
                for key in keys:
                    source=np.asarray([getattr(m,key) for m in models])[ind]
                    wp.to_torch(getattr(self.wm,key))[:]=self.tensor(source)
                self.support_z=self.tensor(np.array([R/(1-2*m.geom_quat[0,2]**2)-.00010 for m in models])[ind])
                self.domain_context=self.tensor(np.array([[5*(m.body_mass[1]-.2771),40*m.body_ipos[1,0],
                     30*(m.body_ipos[1,2]-.0365),m.geom_friction[0,0]-1] for m in models])[ind])
            else:
                self.wm=mw.put_model(self.mj)
            self.wd=mw.make_data(self.mj,nworld=n,nconmax=16,njmax=56)
            self.q=wp.to_torch(self.wd.qpos);self.v=wp.to_torch(self.wd.qvel)
            self.ctrl=wp.to_torch(self.wd.ctrl);self.external=wp.to_torch(self.wd.xfrc_applied)
            self.warm=wp.to_torch(self.wd.qacc_warmstart)
        self.time=t.zeros(n,dtype=t.long,device=device)
        self.lanes=t.arange(n,device=device)
        self.scale=self.tensor(SCALES)
        self.context_scale=self.tensor([0.,0.,0.,.24])
        self.sigma=self.tensor([.0015,.015,.0012,.015,.002,.014])
        self.q_reset=self.tensor(self.mj.qpos0)
        self.param=t.zeros(n,10,device=device)
        self.cmd=t.zeros(n,2,device=device)
        self.goal=self.cmd.clone()
        self.request=self.cmd.clone()
        self.actual=self.cmd.clone()
        self.last2=self.cmd.clone()
        self.previous=self.cmd.clone()
        self.est=t.zeros(n,10,device=device)
        self.imu=t.zeros(n,6,device=device)
        self.tlen=max(10,round(.065/dt))
        self.slot=0
        self.ring=t.zeros(self.tlen,n,10,device=device)
        self.history_ring=t.zeros(self.tlen,n,16,device=device)
        self.reset(t.ones(n,dtype=t.bool,device=device))
        if device=="cuda":
            self.stream=wp.Stream("cuda:0")
            self.ts=wp.stream_to_torch(self.stream)
            t.cuda.synchronize()
            with wp.ScopedStream(self.stream):
                mw.step(self.wm,self.wd)
                with wp.ScopedCapture() as cap:
                    for _ in range(self.m):mw.step(self.wm,self.wd)
            self.graph=cap.graph
            wp.synchronize_stream(self.stream)
        self.reset(t.ones(n,dtype=t.bool,device=device))
        self.commands()

    def rand(self,*shape):
        return t.rand(*shape,device=self.device)

    def angle(self):
        a,b,c,d=self.q[:,3:7].T
        roll=t.atan2(2*(a*b+c*d),1-2*(b.square()+c.square()))
        pitch=t.asin((2*(a*c-d*b)).clamp(-1,1))
        yaw=t.atan2(2*(a*d+b*c),1-2*(c.square()+d.square()))
        return pitch,roll,yaw

    def read_sensors(self):
        pitch,roll,yaw=self.angle()
        rate=self.v[:,4];rr=self.v[:,3];yr=self.v[:,5]
        wheels=self.v[:,6:8]
        odo=R*(wheels.mean(1)+rate)
        distance=R*(self.q[:,7:9].mean(1)+pitch)
        return t.column_stack((pitch,rate,roll,rr,yaw,yr,odo,distance,wheels[:,1]-wheels[:,0],
                               self.q[:,2]))

    def reset(self,mask):
        p=self.rand(self.n,10)*2-1
        self.param=t.where(mask[:,None],p,self.param)
        q=self.q_reset.expand(self.n,-1).clone()
        tilt=(.026 if self.evaluation else .028+.095*self.progress)*p[:,0]
        if self.evaluation and self.scenario==16:tilt=.30+.09*p[:,0]
        if self.evaluation and self.scenario==19:tilt=.90+.10*p[:,0]
        q[:,2]=self.support_z
        q[:,3]=(tilt/2).cos();q[:,5]=(tilt/2).sin()
        self.q[:]=t.where(mask[:,None],q,self.q)
        self.v[:]=t.where(mask[:,None],0,self.v)
        self.warm[:]=t.where(mask[:,None],0,self.warm)
        self.time=t.where(mask,0,self.time)
        z=self.read_sensors()
        self.est=t.where(mask[:,None],z,self.est)
        self.imu=t.where(mask[:,None],z[:,:6],self.imu)
        self.ring=t.where(mask[None,:,None],z[None],self.ring)
        self.history_ring=t.where(mask[None,:,None],0,self.history_ring)
        self.goal=t.where(mask[:,None],t.column_stack((z[:,7],z[:,4])),self.goal)
        self.request=t.where(mask[:,None],0,self.request)
        self.actual=t.where(mask[:,None],0,self.actual)
        self.previous=t.where(mask[:,None],0,self.previous)
        self.last2=t.where(mask[:,None],0,self.last2)

    def commands(self,mask=None):
        tm=self.time*self.dt
        z=0*tm
        if self.evaluation:
            i=self.scenario
            sp=z;tw=z
            if i in (1,4):sp=t.where((tm>.5)&(tm<2.5),.21,t.where((tm>3.7)&(tm<5.4),-.20,0))
            if i==2:sp=.23*t.sin(2*math.pi*.85*tm)*(tm>.4)
            if i in (3,6,9,10,15):sp=.25*t.where((tm/.48).floor().long()%2==0,1,-1)*(tm>.35)
            if i in (5,6):tw=1.30*t.sin(tm*3.2)*(tm>.35)
            if i in (11,12,13,14):sp=t.where((tm>.55)&(tm<6.3),.22,0)
            if i==7:sp=t.where((tm>.6)&(tm<2.25),.12,0)
            if i==8:sp=t.where((tm>1.)&(tm<4.),.09,0)
            if i==15:tw=1.6*t.sin(2.7*tm)
            if i==17:sp=t.where((tm>.55)&(tm<2.65),.48,t.where((tm>3.35)&(tm<6.4),-.48,0))
            if i==18:
                sp=.41*t.where((tm/.53).floor().long()%2==0,1,-1)*(tm>.38)
                tw=2.1*t.sin(3.4*tm)*(tm>.55)
        else:
            p=self.param
            amp=.39+.61*self.progress
            phase=tm/(.42+.52*(1+p[:,5]))+p[:,6]
            sp=(.44 if self.agile else .33)*amp*p[:,2]*t.where(phase.floor().long()%2==0,1,-1)*(tm>.40)
            sp*=~((tm>2.1)&(tm<2.8)&(p[:,5]>.1))
            tw=1.65*amp*p[:,3]*t.sin(tm*(1.4+p[:,7])+p[:,8])*(tm>.45)
        self.cmd=t.column_stack((sp,tw))

    def observe(self,record=False):
        p,pr,r,rr,ya,yr,v,d,wd,h=self.est.T
        vg,wg=self.cmd.T
        ye=self.goal[:,1]-ya
        ye=t.atan2(ye.sin(),ye.cos())
        err=self.goal[:,0]-d
        voltage=7.55+.75*self.param[:,4] if not self.evaluation or self.scenario==10 else t.full_like(v,8.19)
        obs=t.column_stack((err,v,p,pr,ye,yr,r,rr,wd*R,self.actual[:,0],self.actual[:,1],
                           vg,wg,voltage-7.5,self.request[:,0]/4,self.request[:,1]/4))
        ob=(obs/self.scale).clamp(-6,6)
        if self.history:
            if record:self.history_ring[self.slot]=ob
            ob=t.cat([ob]+[self.history_ring[(self.slot-round(.015*i/self.dt))%self.tlen]
                         for i in range(1,self.history+1)],1)
        true=self.read_sensors()
        priv=t.cat((ob,true[:,[0,1,2,3,5,6]]*self.tensor([4,1,4,1,1,4]),self.domain_context+self.param[:,[2,4,7,9]]*self.context_scale),1)
        return ob,priv

    def physics(self):
        if self.device=="cpu":
            q,v,c,f,b=[a.numpy() for a in (self.q,self.v,self.ctrl,self.external,self.warm)]
            for i,d in enumerate(self.cpu):
                d.qpos[:]=q[i];d.qvel[:]=v[i];d.ctrl[:]=c[i]
                d.xfrc_applied[:]=f[i];d.qacc_warmstart[:]=b[i]
                mj.mj_step(self.mj,d,nstep=self.m)
                q[i]=d.qpos;v[i]=d.qvel;b[i]=d.qacc_warmstart
        else:
            s=t.cuda.current_stream()
            self.ts.wait_stream(s)
            with wp.ScopedStream(self.stream):wp.capture_launch(self.graph)
            s.wait_stream(self.ts)

    def step(self,action):
        raw=action.clamp(-1,1)*4
        vg,wg=self.cmd.T
        delta=raw-self.previous
        self.previous=raw
        # Task semantics are integrated raw distance/heading requests. No filtered
        # motion command, position controller, or compensation enters the actor.
        self.goal+=self.cmd*self.dt
        strength=t.ones_like(vg)
        voltage=t.full_like(vg,8.19)
        delayed=self.request
        tau=.0011
        if not self.evaluation:
            strength=1+.24*self.progress*self.param[:,9]
            voltage=7.55+.75*self.param[:,4]
            delayed=t.where((self.param[:,7]>.65)[:,None],self.last2,delayed)
        elif self.scenario==10:
            strength*=.72;voltage*=.82;delayed=self.last2;tau=.0022
        # Voltage headroom, shared by baseline and RL; no motion-domain DOB in
        # the actuator model. Kt scaling is a plant parameter, not an observation.
        cap=((voltage[:,None]/math.sqrt(3)-.00788*self.v[:,6:8].abs())/.09).clamp(0,4)
        u=t.minimum(t.maximum(delayed,-cap),cap)
        if self.identified:
            # Historical q-axis frequency fit. Keep the one-sample upper-layer
            # transport assumption separate from the identified motor latency.
            tau=.0003873063 if self.scenario!=10 else .00080
            delay=.0002725059
            span=self.dt-delay
            f=1-math.exp(-span/tau)
            iq_mean=(self.actual*delay+u*span+(self.actual-u)*(tau*f))/self.dt
            self.actual=self.actual+(u-self.actual)*f
        else:
            self.actual=self.actual+(u-self.actual)*(1-math.exp(-self.dt/tau))
            iq_mean=self.actual
        self.last2=self.request
        self.request=raw
        self.ctrl[:]=KT*strength[:,None]*iq_mean
        self.external[:]=0
        if self.scenario in (8,15) and self.evaluation:
            force=1.5*((self.time%round(2.6/self.dt))<round(.040/self.dt))*(self.time>round(1.5/self.dt))
            self.external[:,1,0]=force
            self.external[:,1,4]=force*.025
        if not self.evaluation:
            push=((self.time>round(1.9/self.dt))&(self.time<round(1.94/self.dt)))*self.progress
            self.external[:,1,0]=push*self.param[:,1]*1.35
        self.physics()
        self.time+=1
        self.slot=(self.slot+1)%self.tlen
        z=self.read_sensors()
        self.ring[self.slot]=z
        aged=self.ring[(self.slot-max(1,round((.014 if self.scenario==10 else .004)/self.dt)))%self.tlen]
        new_imu=self.time*self.m//5!=(self.time-1)*self.m//5
        noisy=aged[:,:6]+(self.rand(self.n,6)-.5)*self.sigma*(3. if self.scenario==10 else 1.)
        self.imu=t.where(new_imu[:,None],noisy,self.imu)
        self.est=t.cat((self.imu,aged[:,6:]),1)
        # Reward truth includes slip. Actor sees only wheel odometry.
        pitch,roll,yaw=self.angle()
        sp=self.v[:,0]*yaw.cos()+self.v[:,1]*yaw.sin()
        side=-self.v[:,0]*yaw.sin()+self.v[:,1]*yaw.cos()
        yrate=self.v[:,5]
        pe=self.goal[:,0]-z[:,7]
        ye=self.goal[:,1]-yaw;ye=t.atan2(ye.sin(),ye.cos())
        ve=(sp-vg)/.20;we=(yrate-wg)/1.0
        angle=(pitch/.17).square()+(roll/.18).square()
        stable=.7*t.exp(-angle)
        reward=(1.6*t.exp(-ve.square())-.28*ve.square())*self.tracking
        reward+=.76*t.exp(-we.square())-.11*we.square()+stable
        reward-=.33*angle+.07*self.v[:,4].square()+.25*side.square()
        reward-=.16*(pe/.19).square().clamp(0,5)+.15*(ye/.6).square()
        reward-=.10*(self.actual/4).square().mean(1)+.65*(delta/4).square().mean(1)
        if self.agile:
            reward-=1.40*((ve.square()+.035).sqrt()-.187)+.55*((we.square()+.035).sqrt()-.187)
        tilt_limit=.72
        if self.evaluation and self.scenario==19:
            tilt_limit=t.where(self.time*self.dt<.55,1.13,.72)
        fail=(pitch.abs()>tilt_limit)|(roll.abs()>.55)|(self.q[:,2]<.018)|(~t.isfinite(self.q).all(1))
        reward=t.nan_to_num(reward-11*fail,nan=-11.,posinf=-11.,neginf=-11.)
        timeout=self.time>=self.horizon
        rec=t.column_stack((vg,sp,wg,yrate,pitch,roll,yaw,self.goal[:,1],z[:,7],self.goal[:,0],
                           self.actual,fail.float(),reward,self.q,self.v))
        self.commands()
        ob,priv=self.observe(True)
        return reward,fail,timeout,t.nan_to_num(ob),t.nan_to_num(priv),rec
