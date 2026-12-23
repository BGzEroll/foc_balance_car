"""Stage two plant reusing the published CAD model and delayed encoder/IMU observations."""
from pathlib import Path
import os,sys,math
import xml.etree.ElementTree as ET
import numpy as np
import torch as t
import mujoco as mj

ROOT=Path(__file__).resolve().parents[1]
LEGACY=Path(os.getenv("FOCBAL_LEGACY",str(ROOT.parent/"rl-blackbox")))/"code"
sys.path.insert(0,str(LEGACY))
import car_env
from car_env import Car,R,KT
from tasks import command

_original_xml=car_env.model_xml

def scene_xml(variant="flat",visualization=False):
    if variant not in ("slope_val","course2"):
        return _original_xml(variant,visualization)
    root=ET.fromstring(_original_xml("flat",visualization))
    world=root.find("worldbody")
    if variant=="slope_val":
        world.find("geom").set("euler","0 -.062 0")
    else:
        levels=[(.175,.405,0,.012,.8),(.405,.652,.012,.012,.81),
                (.652,.984,.012,0,.80),(1.014,1.325,0,0,.26)]
        for j,(lo,hi,z0,z1,mu) in enumerate(levels):
            angle=math.atan2(z1-z0,hi-lo)
            half=.5*math.hypot(hi-lo,z1-z0)
            ET.SubElement(world,"geom",name=f"section{j}",type="box",
                pos=f"{(lo+hi)/2} 0 {(z0+z1)/2-.002+.0002}",euler=f"0 {-angle} 0",
                size=f"{half} .31 .002",priority="3",friction=f"{mu} .003 .0001",
                rgba=(".25 .56 .72 1" if j==3 else ".62 .43 .22 1"))
        for j,x in enumerate((.51,.55,.59)):
            ET.SubElement(world,"geom",name=f"seam{j}",type="box",pos=f"{x} 0 .0125",
                size=".008 .29 .0012",priority="3",friction=".8 .003 .0001",rgba=".88 .61 .33 1")
    return ET.tostring(root,encoding="unicode")

car_env.model_xml=scene_xml

class StageCar(Car):
    def __init__(self,n,device,history=0,task=None,randomize=False,legacy_reward=False):
        self.task=task;self.legacy_reward=legacy_reward
        self.motion_stage=0.;self.effort_weight=0.
        self.responsive=False
        self.curriculum_mix=1.
        self.contacts_ready=False
        self.backend_fault_count=t.zeros((),device=device,dtype=t.long)
        super().__init__(n,device,.005,history,evaluation=task is not None,variant=task.variant if task else "flat",
                         randomize=False)
        self.chassis=self.mj.body("base_link").id
        self.mj.opt.disableflags |= int(mj.mjtDisableBit.mjDSBL_AUTORESET)
        self.geom_body=self.mj.geom_bodyid
        self.body_ids=[i for i in range(self.mj.ngeom)
                       if self.geom_body[i]==self.chassis and self.mj.geom_contype[i]]
        self.world_ids=self.tensor(np.array(self.geom_body)==0).bool()
        self.body_mask=t.zeros(self.mj.ngeom,device=device,dtype=t.bool)
        self.body_mask[self.body_ids]=True
        self.contact_run=t.zeros(n,device=device)
        sizes=self.mj.geom_size[self.body_ids]
        pos=self.mj.geom_pos[self.body_ids]
        self.box=self.tensor(np.column_stack((pos[:,0],pos[:,2],sizes[:,0],sizes[:,2])))
        self.had_wheels=t.zeros(n,device=device,dtype=t.bool)
        self.delay=self.tensor(np.full(n,.0035))
        self.tau=self.tensor(np.full(n,.00070))
        self.strength=self.tensor(np.ones((n,2)))
        self.voltage=self.tensor(np.full(n,8.19))
        self.sensor_lag=self.tensor(np.full(n,.0045))
        if task:
            self.wheel_ring=t.zeros(self.tlen,n,2,device=device)
            self.wheel_obs=t.zeros(n,2,device=device)
        self.scale_true=self.tensor([4,1,4,1,1,4])
        if device=="cuda":
            from car_env import mw,wp
            wp.synchronize_stream(self.stream)
            self.wd=mw.make_data(self.mj,nworld=n,nconmax=36,njmax=144)
            self.q=wp.to_torch(self.wd.qpos)
            self.v=wp.to_torch(self.wd.qvel)
            self.ctrl=wp.to_torch(self.wd.ctrl)
            self.external=wp.to_torch(self.wd.xfrc_applied)
            self.warm=wp.to_torch(self.wd.qacc_warmstart)
            self.overflow=wp.to_torch(self.wd.overflow)
            self.contact_geom=wp.to_torch(self.wd.contact.geom)
            self.contact_dist=wp.to_torch(self.wd.contact.dist)
            self.contact_world=wp.to_torch(self.wd.contact.worldid)
            self.contact_count=wp.to_torch(self.wd.nacon)
            self.contact_lanes=t.arange(len(self.contact_dist),device=device)
            if randomize and not task:
                self.continuous_domains(wp)
            else:
                self.capture()
        if task:
            self.horizon=round(task.duration/self.dt)
            tm=np.arange(self.horizon+4)*self.dt
            target=command(task,tm)
            self.commands_raw=self.tensor(target)
            self.target_position=float(target[:,0].sum()*self.dt)
        self.contacts_ready=True
        self.reset(t.ones(n,dtype=t.bool,device=device))
        self.commands()

    def continuous_domains(self,wp):
        from car_env import mw
        fields=("body_mass","body_inertia","body_ipos","body_iquat","body_subtreemass",
                 "body_invweight0","dof_invweight0","geom_friction","geom_quat")
        host=mj.MjModel.from_xml_string(scene_xml())
        wm=mw.put_model(host,batch_sizes={key:self.n for key in fields})
        rng=np.random.default_rng(61737)
        collected={k:[] for k in fields}
        context=[]
        for i in range(self.n):
            factor=rng.uniform(.86,1.17); offset=rng.uniform(-.0035,.0035)
            gravity_plane=rng.uniform(-.062,.062);mu=rng.uniform(.39,1.12)
            host.body_mass[self.chassis]=.2771*factor
            original=self.mj
            host.body_inertia[self.chassis]=original.body_inertia[self.chassis]*factor*rng.uniform(.90,1.10,3)
            host.body_ipos[self.chassis,0]=original.body_ipos[self.chassis,0]+offset
            host.body_ipos[self.chassis,2]=original.body_ipos[self.chassis,2]+rng.uniform(-.004,.005)
            host.geom_friction[0,0]=mu
            host.geom_quat[0]=[math.cos(gravity_plane/2),0,math.sin(gravity_plane/2),0]
            mj.mj_setConst(host,mj.MjData(host))
            for k in fields:collected[k].append(getattr(host,k).copy())
            context.append([factor-1,50*offset,gravity_plane*8,mu-.75])
        for k in fields:
            wp.to_torch(getattr(wm,k))[:]=self.tensor(np.stack(collected[k]))
        self.wm=wm
        self.support_z=self.tensor(R/np.cos(np.array(context)[:,2]/8)-.0001)
        self.domain_context=self.tensor(context)
        self.capture()

    def capture(self):
        from car_env import mw,wp
        wp.synchronize_device()
        with wp.ScopedStream(self.stream):
            with wp.ScopedCapture() as cap:
                for _ in range(self.m):mw.step(self.wm,self.wd)
        self.graph=cap.graph

    def reset(self,mask):
        super().reset(mask)
        if not self.contacts_ready:return
        p=self.param
        q=self.q
        limit=self.task.tilt if self.task else (.06+.69*self.motion_stage)
        tilt=p[:,0]*limit
        if self.task and self.task.kind=="recovery":
            # Reserve full positive and negative cases. Large tilts are not teleported upright.
            tilt=t.where(p[:,0]>=0,1.,-1.)*limit*(.91+.09*p[:,0].abs())
        if self.task and self.task.name=="rest_contact":
            tilt=t.where(p[:,0]>=0,limit,-limit)
        z0=(tilt.cos()[:,None]*self.box[:,1]-tilt.sin()[:,None]*self.box[:,0]
            -tilt.sin().abs()[:,None]*self.box[:,2]-tilt.cos().abs()[:,None]*self.box[:,3])
        height=t.maximum(self.support_z,-z0.min(1).values-.00008)
        if self.task and self.task.name=="rest_contact":
            # Passive CAD model settles on top edge and tires at this height and pitch.
            height=t.full_like(height,.0323)
        q[:,2]=t.where(mask,height,q[:,2])
        q[:,3]=t.where(mask,(tilt*.5).cos(),q[:,3])
        q[:,5]=t.where(mask,(tilt*.5).sin(),q[:,5])
        rate=self.task.omega if self.task else (.1+.95*self.motion_stage)
        self.v[:,4]=t.where(mask,p[:,1]*rate,self.v[:,4])
        initial=self.read_sensors()
        self.est=t.where(mask[:,None],initial,self.est)
        self.imu=t.where(mask[:,None],initial[:,:6],self.imu)
        self.goal=t.where(mask[:,None],initial[:,[7,4]],self.goal)
        self.ring=t.where(mask[None,:,None],initial[None],self.ring)
        if self.task:
            self.wheel_ring[:,mask]=q[mask,7:9]
            self.wheel_obs[mask]=q[mask,7:9]
        self.contact_run=t.where(mask,0.,self.contact_run)
        self.had_wheels=self.had_wheels&~mask
        if self.device=="cuda":
            self.overflow.copy_(t.where(mask,0,self.overflow))
        if self.task:
            self.delay.fill_(self.task.delay)
            self.tau.fill_(.00070 if self.task.delay<.008 else .0014)
            self.strength.fill_(self.task.kt)
            self.voltage.fill_(self.task.voltage)
            self.sensor_lag.fill_(.010 if self.task.delay>.008 else .0045)
        else:
            self.delay=t.where(mask,.004+.0034*p[:,7],self.delay)
            self.tau=t.where(mask,.00085+.0005*p[:,8],self.tau)
            self.voltage=t.where(mask,7.50+.75*p[:,4],self.voltage)
            factor=1.+.21*p[:,9,None]+p[:,[0,1]]*.045
            self.strength=t.where(mask[:,None],factor,self.strength)
            self.sensor_lag=t.where(mask,.0047+.0039*p[:,8],self.sensor_lag)

    def commands(self,mask=None):
        if not self.contacts_ready:return super().commands(mask)
        if self.task:
            self.cmd=self.commands_raw[self.time.clamp(max=len(self.commands_raw)-1)]
            return
        tm=self.time*self.dt
        p=self.param
        mode=(5*(p[:,6]+1)).long().clamp(0,9)
        level=self.motion_stage*self.curriculum_mix
        amp=(.18+.42*level)*p[:,2]
        if self.responsive:
            amp=(.24+.47*level)*p[:,2]
        phase=(tm-.5)/(.30+(.75-.35*level)*(1+p[:,5]))
        square=amp*t.where(phase.floor().long()%2==0,1.,-1.)
        if self.responsive:
            sustained=.7+(1.-.73*level)*(1+p[:,5])
            square=amp*t.where(((tm-.5)/sustained).floor().long()%2==0,1.,-1.)
        sine=amp*t.sin((tm-.5)*(2.8+6*level*(1+p[:,7])))
        step=amp*t.where(tm<2.55,1.,0.)
        v=t.where(mode<4,square,t.where(mode<6,sine,step))
        v*=((tm>.5)&(tm<4.7)&(mode!=9))
        w=(.8+2.30*level)*p[:,3]*t.where(mode==9,1.,t.sin(tm*(2+p[:,0])))
        w*=((tm>.57)&(tm<4.65)&(mode>=4))
        self.cmd=t.column_stack((v,w))

    def observe(self,record=False):
        ob,priv=super().observe(False)
        if not self.contacts_ready:return ob,priv
        ob[:,13]=((self.voltage-7.5)/1.5).clamp(-6,6)
        if self.history and record:
            self.history_ring[self.slot]=ob[:,:16]
        priv[:,13]=ob[:,13]
        return ob,priv

    def chassis_contact(self):
        if self.device=="cpu":
            test=[any(c.dist<0 and
                      (self.geom_body[c.geom[0]]==0 and c.geom[1] in self.body_ids or
                       self.geom_body[c.geom[1]]==0 and c.geom[0] in self.body_ids)
                      for c in d.contact[:d.ncon]) for d in self.cpu]
            return t.tensor(test)
        ga,gb=self.contact_geom.long().clamp(0,self.mj.ngeom-1).T
        active=(self.contact_lanes<self.contact_count[0])&(self.contact_dist<0)
        hit=active&((self.body_mask[ga]&self.world_ids[gb])|(self.body_mask[gb]&self.world_ids[ga]))
        out=t.zeros(self.n,device=self.device)
        out.scatter_add_(0,self.contact_world.long().clamp(0,self.n-1),hit.float())
        return out>0

    def step(self,action):
        raw=t.nan_to_num(action).clamp(-1,1)*4.
        cmd=self.cmd
        self.goal+=cmd*self.dt
        if self.task and self.task.kind=="position":
            self.goal[:,0]=self.target_position*(self.time*self.dt>=.6)

        if self.task and self.task.name=="midrun_dynamics":
            self.strength[:]=t.where((self.time*self.dt>3.1)[:,None],.80,1.)
        cap=((self.voltage[:,None]/math.sqrt(3)-.00788*self.v[:,6:8].abs())/.09).clamp(0,4)
        # Exact endpoint and mean torque for the identified first order Iq lag
        # with a fractional control-packet transport time inside the held interval.
        d0=(self.delay-self.dt).clamp(0,self.dt)
        d1=self.delay.clamp(0,self.dt)-d0
        d2=self.dt-d0-d1
        current=self.actual
        moment=t.zeros_like(current)
        for ref,span in ((self.last2,d0),(self.request,d1),(raw,d2)):
            u=t.minimum(t.maximum(ref,-cap),cap)
            tau=self.tau[:,None]
            h=span[:,None]
            f=-t.expm1(-h/tau)
            moment+=u*h+(current-u)*tau*f
            current=current+(u-current)*f
        self.actual=current
        self.last2,self.request=self.request,raw
        self.ctrl[:]=self.strength*(KT/self.dt)*moment
        self.external.zero_()
        if self.task and self.task.name=="long_disturb":
            q=self.time*self.dt
            scale=(q.remainder(3.13)<.043)*(q>1.4)*self.task.push*t.cos(q*2.3)
            self.external[:,self.chassis,0]=scale
            self.external[:,self.chassis,1]=.44*scale
        elif self.task and self.task.push:
            q=self.time*self.dt
            scale=((q>=2.24)&(q<2.29)).float()*self.task.push
            self.external[:,self.chassis,1 if self.task.name=="side_impulse" else 0]=scale
            self.external[:,self.chassis,4]=scale*.028
        elif self.task and self.task.kind=="long":
            q=self.time*self.dt
            scale=(q.remainder(3.13)<.043)*(q>1.4)*1.70*t.cos(q*2.3)
            self.external[:,self.chassis,0]=scale
            self.external[:,self.chassis,1]=.44*scale
        elif not self.task:
            active=(self.time*self.dt>1.8)&(self.time*self.dt<1.846)
            self.external[:,self.chassis,0]=active*self.param[:,1]*2.2*self.motion_stage
            self.external[:,self.chassis,1]=active*self.param[:,0]*.70*self.motion_stage
        if self.device=="cuda":
            self.overflow.zero_()
        self.physics()
        invalid=(~t.isfinite(self.q).all(1))|(~t.isfinite(self.v).all(1))
        # Exclude solver explosions beyond even airborne/no-load operating scales.
        # No bound on the angle itself is used to end an episode.
        invalid|=(self.v[:,:3].abs().amax(1)>20.)|(self.v[:,3:6].abs().amax(1)>120.)
        invalid|=self.v[:,6:8].abs().amax(1)>850.
        if self.device=="cuda":
            # Allocation/invalid-acceleration bits are numerical faults. A line
            # search iteration cap alone is not a fall or a corrupted observation.
            invalid |= (self.overflow & (1|2|4|8|16|32|64|128|256|4096))!=0
        self.backend_fault_count+=invalid.sum()
        self.q.copy_(t.where(invalid[:,None],self.q_reset,self.q))
        self.v.copy_(t.where(invalid[:,None],0.,self.v))
        self.time+=1
        self.slot=(self.slot+1)%self.tlen
        z=self.read_sensors()
        self.ring[self.slot]=z
        k=self.sensor_lag/self.dt
        lo=k.floor().long()
        near=self.ring[(self.slot-lo)%self.tlen,self.lanes]
        far=self.ring[(self.slot-lo-1)%self.tlen,self.lanes]
        aged=near+(k-lo)[:,None]*(far-near)
        if self.task:
            self.wheel_ring[self.slot]=self.q[:,7:9]
            near_wheel=self.wheel_ring[(self.slot-lo)%self.tlen,self.lanes]
            far_wheel=self.wheel_ring[(self.slot-lo-1)%self.tlen,self.lanes]
            self.wheel_obs=near_wheel+(k-lo)[:,None]*(far_wheel-near_wheel)
        noise=(self.rand(self.n,6)-.5)*self.sigma*(2.8 if self.task and self.task.delay>.008 else 1.)
        self.imu=aged[:,:6]+noise
        self.est=t.cat((self.imu,aged[:,6:]),1)
        p,roll,yaw=self.angle()
        speed=self.v[:,0]*yaw.cos()+self.v[:,1]*yaw.sin()
        yr=self.v[:,5]
        contact=self.chassis_contact()
        clear=~contact & (p.abs()<.58)&(roll.abs()<.40)
        self.had_wheels|=clear
        self.contact_run=t.where(contact,self.contact_run+self.dt,0.)
        # Persistent chassis support or chassis drag aborts ordinary movement.
        # Starts on the support can unload before the same contact criterion applies.
        grace=self.time*self.dt<1.15
        fall = (self.contact_run>.18)&(self.had_wheels|~grace)
        fall |= invalid

        ve=(speed-cmd[:,0])/.30
        we=(yr-cmd[:,1])/1.6
        heading=self.goal[:,1]-yaw
        heading=t.atan2(heading.sin(),heading.cos())
        err=(self.goal[:,0]-z[:,7])/.18
        quiet=cmd[:,0].abs()<.03
        effort=raw.square().sum(1)/32
        slew=((raw-self.previous)/4.).square().mean(1)
        self.previous=raw
        if self.legacy_reward:
            angle=(p/.17).square()+(roll/.18).square()
            reward=1.6*t.exp(-(speed-cmd[:,0]).square()/.04)-.28*(speed-cmd[:,0]).square()/.04
            reward+=.76*t.exp(-(yr-cmd[:,1]).square())+.7*t.exp(-angle)-.33*angle
            reward-=.07*self.v[:,4].square()+.16*err.square().clamp(0,5)+.15*(heading/.6).square()
            reward-=.1*effort+.65*slew
        else:
            # Upright pitch is not an objective. At motion, tracking costs dominate.
            # Position and heading reward hold only when the requested axis is quiet.
            if self.responsive:
                reward=2.0-4.6*((ve.square()+.04).sqrt()-.2)-1.8*((we.square()+.04).sqrt()-.2)
            else:
                reward=1.8-2.6*ve.square().clamp(max=7)-1.10*we.square().clamp(max=7)
            reward-=.62*quiet*err.square().clamp(max=6)
            reward-=.36*(cmd[:,1].abs()<.15)*(heading/.60).square().clamp(max=6)
            reward-=self.effort_weight*(effort+slew)
            reward-=.45*contact
            demand=(cmd[:,0].abs()>.055)
            forward=(speed*cmd[:,0].sign()/(cmd[:,0].abs()+.09)).clamp(-1.3,1.)
            reward+=.85*demand*forward
        reward=t.nan_to_num(reward.clamp(-45,5)-70*fall,nan=-70.,posinf=-70.,neginf=-70.)
        timeout=self.time>=self.horizon
        rec=t.column_stack((cmd[:,0],speed,cmd[:,1],yr,p,roll,yaw,self.goal[:,1],z[:,7],self.goal[:,0],
                           self.actual,fall.float(),reward,self.q,self.v,contact.float(),invalid.float()))
        self.commands()
        ob,priv=self.observe(True)
        return reward,fall,timeout,t.nan_to_num(ob),t.nan_to_num(priv),rec
