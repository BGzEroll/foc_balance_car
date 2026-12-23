"""Frozen task contracts. Test cases and validation cases use separate conditions."""
from dataclasses import dataclass,asdict
import numpy as np

@dataclass(frozen=True)
class Task:
    name:str
    kind:str
    variant:str="flat"
    amplitude:float=.25
    period:float=2.
    turn:float=0.
    duration:float=8.
    tilt:float=.025
    omega:float=0.
    push:float=0.
    delay:float=.0035
    voltage:float=8.19
    kt:float=1.
    tier:str="nominal"

def command(task,t):
    """Return raw speed, yaw rate, and explicit position or heading targets."""
    q=np.asarray(t); z=np.zeros_like(q); v=z.copy(); w=z.copy()
    if task.kind in ("step","brake","payload","position"):
        v=np.where((q>=.6)&(q<3.4),task.amplitude,0.)
        if task.kind=="step":v-=np.where((q>=4.2)&(q<6.5),task.amplitude,0.)
    if task.kind=="sine":v=np.where((q>=.6)&(q<task.duration-1.),task.amplitude*np.sin(2*np.pi*(q-.6)/task.period),0.)
    if task.kind in ("reverse","combined","payload","latency","long"):
        phase=np.floor((q-.6)/(task.period/2)).astype(int)
        wavy=task.amplitude*(-1.)**phase
        if task.kind=="long":
            wavy*=.74+.26*np.sin(.91*q+.30*np.sin(1.8*q))
        v=np.where((q>=.6)&(q<task.duration-1.4),wavy,0.)
    if task.kind=="turn":w=np.where((q>=.6)&(q<.6+task.period),task.turn,0.)
    if task.kind in ("combined","long"):w=np.where((q>=.6)&(q<task.duration-1.4),task.turn*np.sin(3.1*q+.2*np.sin(q)),0.)
    if task.kind in ("course","slope","slip","bumps"):
        v=np.where((q>=.55)&(q<task.duration-2.),task.amplitude,0.)
    if task.kind=="slope_reverse":
        v=np.where((q>=.6)&(q<2.7),task.amplitude,np.where((q>=3.8)&(q<6.),-task.amplitude,0.))
    if task.kind=="impulse":v=np.where((q>=.8)&(q<4.5),task.amplitude,0.)
    return np.stack((v,w),axis=-1).astype(np.float32)

VALID=[
    Task("hold_val","static"),Task("step_val","step",amplitude=.29),
    Task("reverse_val","reverse",amplitude=.27,period=1.46),
    Task("turn_val","turn",turn=1.45,period=1.10),
    Task("slope_val","slope",variant="slope_val",amplitude=.20,tier="interpolation"),
    Task("impulse_val","impulse",amplitude=.17,push=2.0),
    Task("recover_val","recovery",tilt=.47,omega=.45),
    Task("load_val","payload",variant="dr2",amplitude=.24,period=1.6,tier="covered"),
]
SCREEN=VALID+[
    Task("combined_screen","combined",amplitude=.33,period=1.18,turn=1.55),
    Task("reverse_screen","reverse",amplitude=.24,period=1.16),
    Task("terrain_screen","bumps",variant="bumps",amplitude=.21,tier="interpolation"),
    Task("drive_screen","latency",amplitude=.22,period=1.72,delay=.0072,voltage=6.9,kt=.82,tier="covered"),
]
TEST=[
    Task("static","static"),Task("step","step",amplitude=.32),
    Task("hard_step","step",amplitude=.54,tier="limit"),Task("brake","brake",amplitude=.43),
    Task("position","position",amplitude=.18),Task("sine","sine",amplitude=.30,period=1.5),
    Task("reverse","reverse",amplitude=.30,period=1.44),
    Task("rapid_reverse","reverse",amplitude=.25,period=.96,tier="limit"),
    Task("turn90","turn",turn=1.8,period=np.pi/3.6),Task("fast_turn","turn",turn=2.8,period=1.1,tier="limit"),
    Task("combined","combined",amplitude=.38,period=1.42,turn=1.8),
    Task("slope","slope",variant="slope",amplitude=.24,tier="extrapolation"),
    Task("slope_reverse","slope_reverse",variant="slope",amplitude=.22,tier="extrapolation"),
    Task("slip","slip",variant="slip",amplitude=.24,tier="extrapolation"),
    Task("bumps","bumps",variant="bumps",amplitude=.25,tier="interpolation"),
    Task("course","course",variant="course2",amplitude=.26,duration=10,tier="extrapolation"),
    Task("payload","payload",variant="payload",amplitude=.25,period=1.3,tier="extrapolation"),
    Task("latency","latency",amplitude=.26,period=1.28,delay=.009,voltage=6.3,kt=.72,tier="extrapolation"),
    Task("midrun_dynamics","combined",amplitude=.29,period=1.57,turn=1.3,tier="interpolation"),
    Task("impulse","impulse",amplitude=.19,push=2.55),Task("side_impulse","impulse",amplitude=.20,push=2.15),
    Task("recover","recovery",tilt=.60,omega=.80),Task("large_recover","recovery",tilt=.82,omega=1.3,tier="limit"),
    Task("support","recovery",tilt=1.0,omega=0.,tier="limit"),
    Task("long","long",amplitude=.30,period=1.45,turn=1.6,push=1.9,duration=30.),
]
SWEEP=[Task(f"scan_{a:.2f}_{hz:.2f}","sine",amplitude=a,period=1/hz,duration=8.,
            tier="limit" if a*hz>.36 else "boundary")
       for a in (.16,.30,.46,.62) for hz in (.25,.50,.85,1.25,1.75)]
STRESS=[Task(f"drive_{delay}_{kt}","combined",amplitude=.23,period=2.1,turn=1.05,
             delay=delay*.001,kt=kt*.01,voltage=6.8,tier="parameter_scan")
        for delay in (2,5,9) for kt in (70,85,100)]
STRESS.append(Task("long_disturb","long",amplitude=.28,period=1.55,turn=1.35,push=1.9,duration=30.))
STRESS.append(Task("rest_contact","recovery",tilt=1.74,tier="limit"))
TRANSFER=[
    Task("load_hold","static",variant="payload",tier="extrapolation"),
    Task("load_step","step",variant="payload",amplitude=.41,tier="extrapolation"),
    Task("load_stop","position",variant="payload",amplitude=.22,tier="extrapolation"),
    Task("load_mix","combined",variant="payload",amplitude=.27,period=2.15,turn=1.25,tier="extrapolation"),
]
COURSE_BANDS=((.18,.40),(.45,.65),(.71,.95),(1.03,1.29))
COURSE_END=1.46
