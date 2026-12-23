"""Phase-three training adapter over the archived 3D plant."""
from pathlib import Path
import math
import sys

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


class World(StageCar):
    def __init__(self, n, device, seed, *, hz=200, level=0, domain=False, task=None,
                 orientation="gravity", history=0, regime="gated", reward="alive",
                 variant="flat", episode_s=5.5, switch=False):
        self.generator = torch.Generator(device=device).manual_seed(seed)
        self.ready3 = False
        self.orientation = orientation
        self.phase = level
        self.regime = regime
        self.reward_style = reward
        self.history_count = history
        self.switch = switch
        geometry = task
        if task is None and variant != "flat":
            geometry = Task("variant_geometry", "static", variant=variant)
        super().__init__(n,device,task=geometry,randomize=domain,legacy_reward=reward=="legacy")
        self.task = task
        self.dt = 1. / hz
        self.m = round(self.dt / .001)
        if task:
            at = np.arange(round(task.duration/self.dt)+4) * self.dt
            from tasks import command
            self.commands_raw = self.tensor(command(task, at))
        self.horizon = round((task.duration if task else episode_s)/self.dt)
        self.world_index = torch.arange(n,device=device)
        self.levels = self.tensor(LEVELS)
        self.challenge = torch.zeros(n,device=device,dtype=torch.long)
        self.stimulus = torch.zeros((n, 2),device=device)
        self.stimulus_at = torch.zeros(n,dtype=torch.long,device=device)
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
        return torch.rand(*shape, device=self.device, generator=self.generator)

    def reset(self, mask):
        super().reset(mask)
        if not self.ready3:
            return
        if self.task is None:
            phase = torch.full_like(self.challenge, self.phase)
            if self.regime == "gated":
                # Keep easy tasks in circulation as the hardest strata advance.
                easy = (self.world_index % 10 >= 7).long()+(self.world_index % 10 >= 9).long()
                phase = (phase-easy).clamp(min=0)
            self.challenge = torch.where(mask,phase,self.challenge)
            initial = self.levels[self.challenge]
            tilt = initial[:,0] * self.param[:,0]
            self.q[:,3] = torch.where(mask, (tilt/2).cos(), self.q[:,3])
            self.q[:,5] = torch.where(mask, (tilt/2).sin(), self.q[:,5])
            self.v[:,4] = torch.where(mask, initial[:,1]*self.param[:,1], self.v[:,4])
            sensed = self.read_sensors()
            self.est = torch.where(mask[:,None], sensed, self.est)
            self.ring = torch.where(mask[None,:,None], sensed[None], self.ring)
            self.goal = torch.where(mask[:,None], sensed[:,[7,4]], self.goal)
            self.stimulus = torch.where(mask[:,None], 0., self.stimulus)
            self.stimulus_at = torch.where(mask,round(.45/self.dt),self.stimulus_at)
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
        drive[:,0] *= self.world_index % 13 != 0
        drive[:,1] *= self.world_index % 7 != 0
        self.stimulus = torch.where(redraw[:,None],drive,self.stimulus)
        period = ranges[:,4]*(.68+.64*random[:,1])
        self.stimulus_at = torch.where(redraw,self.time+(period/self.dt).long(),self.stimulus_at)
        enabled = (elapsed>=.45)&(elapsed<(self.horizon*self.dt-.7))
        self.cmd = self.stimulus*enabled[:,None]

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
        if self.task is None:
            # StageCar schedules its force perturbation in seconds. Magnitude follows the measured skill level.
            self.motion_stage = .20*float(self.phase)
            if self.switch:
                elapsed=self.time*self.dt
                scale=torch.where(elapsed>2.2,.68+.12*self.param[:,2],1.)
                self.strength.copy_(scale[:,None]*self.base_drive)
                self.delay.copy_(torch.where(elapsed>2.2,.0072,.0035))
        legacy,fall,timeout,_,_,record=super().step(action)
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
            reward = (.26 + .46*progress + .19*rotation + .09*holding)*self.dt*10.
            if self.reward_style == "shaped":
                # Dense support objective only during the initial stationary skill.
                if self.phase<=1:
                    upright = torch.exp(-((1.-gravity(self.q)[:,2])/.024).clamp(0.,20.))
                    reward += 1.30*upright*quiet*quiet_yaw*self.dt*10.
            reward -= fall.float()*2.5
            reward = torch.where(record[:,32]>.5,0.,reward)
        obs,priv = self.observe3(True)
        return obs,priv,reward,fall,timeout,record
