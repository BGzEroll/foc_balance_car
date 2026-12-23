"""Phase-three training adapter over the archived 3D plant."""
from pathlib import Path
import math
import os
import sys
import time

import numpy as np
import torch as torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "rl-blackbox-v2" / "code"))
from plant import StageCar
from tasks import Task

# Curriculum ranges are in physical units. Curricula only sample training scenarios.
LEVELS = (
    (.008, .025, 0., 0., 2.7),
    (.055, .16, .14, .60, 2.3),
    (.18, .35, .28, 1.2, 1.65),
    (.34, .65, .44, 1.9, 1.15),
    (.53, .95, .62, 2.8, .67),
    (.75, 1.4, .72, 3.2, .37),
)


def gravity(q):
    w, x, y, z = q[..., 3:7].unbind(-1)
    return torch.stack((2*(w*y-x*z), -2*(w*x+y*z), 1-2*(x*x+y*y)), dim=-1)


def limit_torch(device):
    fraction=os.getenv("FOCBAL_CUDA_MEMORY_FRACTION")
    if device=="cuda" and fraction:
        torch.cuda.set_per_process_memory_fraction(float(fraction))


class World(StageCar):
    def __init__(self, n, device, seed, *, hz=200, level=0, domain=False, task=None,
                 orientation="gravity", history=0, regime="gated", reward="alive",
                 variant="flat", episode_s=5.5, switch=False, frontier=False, common_trials=0, focus="mixed",
                 short_mix=False):
        self.generator = torch.Generator(device=device).manual_seed(seed)
        self.common_trials=common_trials
        self.gpu_duty=float(os.getenv("FOCBAL_GPU_DUTY","1")) if device=="cuda" else 1.
        self.duty_steps=0
        self.duty_seconds=0.
        self.ready3 = False
        self.orientation = orientation
        self.phase = level
        self.regime = regime
        self.reward_style = reward
        self.history_count = history
        self.switch = switch
        self.frontier = frontier
        self.focus = focus
        geometry = task
        if task is None and variant != "flat":
            geometry = Task("variant_geometry", "static", variant=variant)
        super().__init__(n,device,task=geometry,randomize=domain,legacy_reward=reward=="legacy")
        self.task = task
        self.dt = 1. / hz
        self.m = round(self.dt / .001)
        length=max(self.tlen,round(.025*history/self.dt)+2)
        if length>self.tlen:
            self.tlen=length
            self.ring=torch.zeros((length,n,10),device=device)
            self.history_ring=torch.zeros((length,n,16),device=device)
            if task:
                self.wheel_ring=torch.zeros((length,n,2),device=device)
        if task:
            at = np.arange(round(task.duration/self.dt)+4) * self.dt
            from tasks import command
            self.commands_raw = self.tensor(command(task, at))
        self.horizon = round((task.duration if task else episode_s)/self.dt)
        self.world_index = torch.arange(n,device=device)
        self.episode_ticks=torch.full((n,),self.horizon,device=device,dtype=torch.long)
        if short_mix and task is None:
            self.episode_ticks[self.world_index%5==0]=min(self.horizon,round(5.5/self.dt))
        self.lane=(self.world_index%common_trials)*12//common_trials if common_trials else self.world_index%12
        self.recovery_lanes=(self.lane%12<4)&(focus=="recovery")
        self.levels = self.tensor(LEVELS)
        self.challenge = torch.zeros(n,device=device,dtype=torch.long)
        self.stimulus = torch.zeros((n, 2),device=device)
        self.stimulus_at = torch.zeros(n,dtype=torch.long,device=device)
        self.brake_segment = torch.ones(n,dtype=torch.bool,device=device)
        self.electrical_randomization = domain or switch
        self.base_drive = torch.ones(n,2,device=device)
        self.gravity_ring = torch.zeros((self.tlen,n,3),device=device)
        self.obs_ring = torch.zeros((self.tlen,n,19),device=device)
        self.dims = 19*(1+history)
        self.critic_dims = self.dims+10
        self.ready3 = True
        if device == "cuda" and hz != 200:
            self.capture()
        self.reset(torch.ones(n,dtype=torch.bool,device=device))
        self.commands()

    def rand(self, *shape):
        if self.common_trials and shape[0]==self.n:
            small=torch.rand(self.common_trials,*shape[1:],device=self.device,generator=self.generator)
            return small.repeat(self.n//self.common_trials,*([1]*(len(shape)-1)))
        return torch.rand(*shape, device=self.device, generator=self.generator)

    def reset(self, mask):
        super().reset(mask)
        if not self.ready3:
            return
        if self.task is None:
            phase = torch.full_like(self.challenge, self.phase)
            if self.regime == "gated":
                # Keep easy tasks in circulation as the hardest strata advance.
                cohort=(self.world_index if not self.common_trials else self.lane)%10
                easy = (cohort >= 7).long()+(cohort >= 9).long()
                if self.frontier:
                    ahead=(cohort < 2).long()
                    easy=easy-ahead
                phase = (phase-easy).clamp(min=0)
                phase = phase.clamp(max=len(LEVELS)-1)
            self.challenge = torch.where(mask,phase,self.challenge)
            initial = self.levels[self.challenge]
            tilt = initial[:,0] * self.param[:,0]
            if self.focus=="recovery":
                supported=self.lane%12==0
                magnitude=torch.where(supported,1.74+.012*self.param[:,3],.66+1.02*(.5+.5*self.param[:,3]))
                difficult=magnitude*self.param[:,0].sign()
                tilt = torch.where(self.recovery_lanes,difficult,tilt)
                lower=(tilt.cos()[:,None]*self.box[:,1]-tilt.sin()[:,None]*self.box[:,0]
                      -tilt.sin().abs()[:,None]*self.box[:,2]-tilt.cos().abs()[:,None]*self.box[:,3])
                support=torch.maximum(self.support_z,-lower.min(1).values-.00008)
                support=torch.where(supported,.0323,support)
                self.q[:,2]=torch.where(mask&self.recovery_lanes,support,self.q[:,2])
            self.q[:,3] = torch.where(mask, (tilt/2).cos(), self.q[:,3])
            self.q[:,5] = torch.where(mask, (tilt/2).sin(), self.q[:,5])
            rate=torch.where(self.recovery_lanes,.9+self.param[:,4]*.4,initial[:,1])
            self.v[:,4] = torch.where(mask,rate*self.param[:,1],self.v[:,4])
            sensed = self.read_sensors()
            self.est = torch.where(mask[:,None], sensed, self.est)
            self.ring = torch.where(mask[None,:,None], sensed[None], self.ring)
            self.goal = torch.where(mask[:,None], sensed[:,[7,4]], self.goal)
            self.stimulus = torch.where(mask[:,None], 0., self.stimulus)
            self.stimulus_at = torch.where(mask,round(.45/self.dt),self.stimulus_at)
            self.brake_segment = self.brake_segment | mask
            if not self.electrical_randomization:
                for name,value in (("delay",.0035),("tau",.00070),("voltage",8.19),("sensor_lag",.0045),("strength",1.)):
                    x = getattr(self,name)
                    x.copy_(torch.where(mask.reshape((-1,)+(1,)*(x.ndim-1)),value,x))
            self.base_drive.copy_(torch.where(mask[:,None], self.strength, self.base_drive))
        self.gravity_ring = torch.where(mask[None,:,None],gravity(self.q)[None],self.gravity_ring)
        self.obs_ring = torch.where(mask[None,:,None],0.,self.obs_ring)

    def commands(self, mask=None):
        if not self.ready3 or self.task:
            return super().commands(mask)
        ranges = self.levels[self.challenge]
        elapsed = self.time*self.dt
        redraw = self.time >= self.stimulus_at
        random = self.rand(self.n,4)
        drive = (2.*random[:,:2]-1.) * ranges[:,2:4]
        drive = drive.sign()*(.44*ranges[:,2:4]+.56*drive.abs())
        drive *= random[:,2:]>self.tensor([.22,.35])
        # Fixed mixes include longitudinal-only, yaw-only, coupled, and hold tasks.
        pattern=self.lane%12
        if self.focus=="yaw":
            drive[:,0] *= (pattern==3)|(pattern>=10)
            drive[:,1] *= (pattern!=0)&(pattern!=3)
        else:
            drive[:,0] *= (pattern>=2)&((pattern<6)|(pattern>=9))
            drive[:,1] *= pattern>=6
        period = ranges[:,4]*(.68+.64*random[:,1])
        if self.focus=="brake":
            self.brake_segment=self.brake_segment^redraw
            drive=drive*(~self.brake_segment)[:,None]
            period=torch.where(self.brake_segment,.47+.24*random[:,2],period*.80)
        self.stimulus = torch.where(redraw[:,None],drive,self.stimulus)
        self.stimulus_at = torch.where(redraw,self.time+(period/self.dt).long(),self.stimulus_at)
        enabled = (elapsed>=.45)&(elapsed<(self.episode_ticks*self.dt-.7))
        enabled &= ~self.recovery_lanes
        self.cmd = self.stimulus*enabled[:,None]
        if self.focus=="periodic":
            phase=self.challenge.float()
            hz=(.33+.16*phase)*(.64+.72*((self.param[:,5]+1)*.5))
            angle=2*math.pi*hz*(elapsed-.45)+self.param[:,7]*math.pi
            wave=torch.column_stack((ranges[:,2]*.81*angle.sin(),ranges[:,3]*.72*(angle*.86+.9).sin()))
            wave[:,0]*=pattern<8
            wave[:,1]*=pattern>=4
            use_wave=(pattern>=2)&(pattern<10)
            self.cmd=torch.where(use_wave[:,None],wave*enabled[:,None],self.cmd)

    def observe3(self, store=False):
        # Direction of gravity is held and interpolated in its own ring, independent of Euler wrapping.
        if store:
            self.gravity_ring[self.slot] = gravity(self.q)
        delay = self.sensor_lag / self.dt
        age = delay.floor().long()
        g0 = self.gravity_ring[(self.slot-age)%self.tlen,self.lanes]
        g1 = self.gravity_ring[(self.slot-age-1)%self.tlen,self.lanes]
        g = g0+(delay-age)[:,None]*(g1-g0)
        p,pr,roll,rr,yaw,yr,v,d,wd,_ = self.est.T
        heading = self.goal[:,1]-yaw
        if self.orientation == "euler":
            g = torch.stack((p,roll,torch.zeros_like(p)),dim=1)
        else:
            sensor0=self.ring[(self.slot-age)%self.tlen,self.lanes]
            sensor1=self.ring[(self.slot-age-1)%self.tlen,self.lanes]
            nominal=sensor0+(delay-age)[:,None]*(sensor1-sensor0)
            dp,dr=p-nominal[:,0],roll-nominal[:,2]
            g=g+torch.stack((dp*g[:,2],-dr*g[:,2],dr*g[:,1]-dp*g[:,0]),dim=-1)
            g=torch.nn.functional.normalize(g,dim=1)
        # Only quantities available to an IMU, encoders, power monitor or command source.
        x = torch.column_stack((5*g[:,0],5*g[:,1],g[:,2],pr/2,rr/2,yr/2,
                               v/.30,wd*.08,(self.goal[:,0]-d)/.25,heading.sin(),heading.cos(),
                               self.cmd[:,0]/.40,self.cmd[:,1]/1.6,self.actual/4.,
                               self.request/4.,(self.voltage-7.5)/1.5,
                               (self.est[:,6]-self.cmd[:,0])/.40)).clamp(-5,5)
        if store:
            self.obs_ring[self.slot] = x
        if self.history_count:
            x = torch.cat([x]+[self.obs_ring[(self.slot-max(1,round(.025*j/self.dt)))%self.tlen]
                               for j in range(1,self.history_count+1)],dim=1)
        privileged = torch.column_stack((self.v[:,:3],self.v[:,3:6],
                                         self.strength, self.delay*100., self.tau*500.))
        return x, torch.cat((x,privileged),dim=1)

    def controls(self, action):
        if self.gpu_duty<1.:
            begin=time.monotonic()
        if self.task is None:
            # StageCar schedules its force perturbation in seconds. Magnitude follows the measured skill level.
            self.motion_stage = .20*float(self.phase)
            if self.switch:
                elapsed=self.time*self.dt
                age=(elapsed-2.3-.94*self.param[:,5]).clamp_min(0.)
                # Keep nominal episodes mixed with unannounced dynamic changes.
                age=age*(self.param[:,6]>-.2)
                after=age>0.
                factor=torch.column_stack((.72+.16*self.param[:,2],.83+.16*self.param[:,3]))
                self.strength.copy_(torch.where(after[:,None],factor,1.)*self.base_drive)
                jitter=.00135*(age*14.2+self.param[:,6]).sin()
                self.delay.copy_(torch.where(after,.0065+.002*self.param[:,7]+jitter,.0035))
                self.sensor_lag.copy_(torch.where(after,.0063+.002*self.param[:,8]-.5*jitter,.0045))
                self.tau.copy_(torch.where(after,.0012+.00055*self.param[:,8],.00070))
                self.voltage.copy_(8.05-(age*(.29+.16*self.param[:,4])).clamp(max=1.55))
        legacy,fall,timeout,_,_,record=super().step(action)
        timeout |= self.time>=self.episode_ticks
        cmd, v, turn, yaw = record[:,:4].T
        position = (record[:,9]-record[:,8]).abs()
        heading = record[:,7]-record[:,6]
        vscale = .090+.30*cmd.abs()
        wscale = .40+.30*turn.abs()
        longitudinal = torch.exp(-((v-cmd)/vscale).square())
        rotation = torch.exp(-((yaw-turn)/wscale).square())
        progress = torch.where(cmd.abs()>.052, longitudinal*.68+.32*(cmd.sign()*v/(cmd.abs()+.028)).clamp(0,1), longitudinal)
        quiet = cmd.abs()<.035
        quiet_yaw = turn.abs()<.15
        holding = .5*(torch.exp(-(position/.115).square())+torch.exp(-4*heading.sin().square()))
        if self.reward_style == "legacy":
            reward = legacy*.035
        else:
            if self.reward_style in ("tracking","long_tracking"):
                # These are task costs. Speed dominates in motion, drift and heading at rest.
                vt=1/(1+(v-cmd).abs()/(.045+.24*cmd.abs()))
                wy=1/(1+(yaw-turn).abs()/(.21+.24*turn.abs()))
                still=1/(1+(position/.075).pow(1.5))
                direction=(cmd.sign()*v/(cmd.abs()+.03)).clamp(0.,1.)
                demand=(cmd.abs()>.055)
                tracking=.57*vt+.25*wy+.18*torch.where(quiet,still,direction* demand)
                reward=(.30+1.15*tracking)*self.dt*10.
            else:
                reward = (.26 + .46*progress + .19*rotation + .09*holding)*self.dt*10.
            if self.reward_style in ("shaped","tracking","long_tracking"):
                # Dense support objective only during the initial stationary skill.
                if self.phase<=1:
                    upright = torch.exp(-((1.-gravity(self.q)[:,2])/.024).clamp(0.,20.))
                    gain=1.30 if self.reward_style=="shaped" else .55
                    reward += gain*upright*quiet*quiet_yaw*self.dt*10.
            if self.reward_style=="long_tracking":
                excess=(self.v[:,:2].norm(dim=1)-cmd.abs()-.28).clamp_min(0.)
                reward=(reward-.90*excess*self.dt*10.).clamp_min(.04*self.dt*10.)
            reward -= fall.float()*2.5
            reward = torch.where(record[:,32]>.5,0.,reward)
        obs,priv = self.observe3(True)
        if self.gpu_duty<1.:
            self.duty_steps+=1
            self.duty_seconds+=time.monotonic()-begin
            if self.duty_steps==24:
                start=time.monotonic()
                torch.cuda.synchronize()
                self.duty_seconds+=time.monotonic()-start
                time.sleep(self.duty_seconds*(1/self.gpu_duty-1.))
                self.duty_steps=0
                self.duty_seconds=0.
        return obs,priv,reward,fall,timeout,record
