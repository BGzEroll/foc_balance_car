"""Frozen validation, regression, and previously unseen causal motion sequences."""
from dataclasses import dataclass

import numpy as np

from world import Task
from tasks import SCREEN, STRESS, SWEEP, TEST, TRANSFER, command


@dataclass(frozen=True)
class Challenge(Task):
    pattern: str = "random"
    stimulus_seed: int = 0
    change: str = ""
    change_s: float = 4.
    bandwidth: float = 0.


VALIDATION = [
    Challenge("val_stationary","static",duration=8.,pattern="hold"),
    Challenge("val_slalom","combined",amplitude=.36,turn=1.6,duration=10.,stimulus_seed=48149),
    Challenge("val_drive_step","step",amplitude=.36,turn=0.,duration=10.,stimulus_seed=8448,change="step"),
    Challenge("val_90","recovery",tilt=1.43,omega=.5,pattern="hold"),
    Challenge("val_slow_slope","slope",amplitude=.22,variant="slope_val",pattern="pulse"),
]

DIAGNOSTIC = [
    Task("learn_v012","step",amplitude=.12),
    Task("learn_yaw045","turn",turn=.45,period=2.0),
    Task("learn_yaw090","turn",turn=.90,period=1.6),
    Task("learn_v028","step",amplitude=.28),
    Task("learn_switch_v015","reverse",amplitude=.15,period=2.6),
    Task("learn_mixed017","combined",amplitude=.17,turn=.65,period=2.7),
]

RECOVERY = [Task(f"large_{degree}","recovery",duration=7.,tilt=np.deg2rad(degree),omega=.8)
            for degree in (48,62,76,89,96)]

ADAPT = [
    Challenge("adapt_drive","combined",amplitude=.21,turn=.44,duration=13.,pattern="S",change="step",change_s=4.2),
    Challenge("adapt_jitter","combined",amplitude=.22,turn=.72,duration=15.,pattern="S",change="jitter",change_s=5.),
    Challenge("adapt_voltage","combined",amplitude=.23,turn=.52,duration=15.,pattern="S",change="fade",change_s=5.3),
]

PERIODIC = [Task(f"periodic_{speed:.2f}_{freq:.2f}","sine",amplitude=speed,period=1/freq,duration=9.)
            for speed in (.21,.37) for freq in (.36,.64,.96)]

ENDURANCE = [Challenge("long_dev_random","combined",amplitude=.34,turn=1.25,duration=27.,
                       stimulus_seed=819540),
             Challenge("long_dev_jitter","combined",amplitude=.33,turn=1.12,duration=31.,
                       stimulus_seed=193500,change="mixed",change_s=7.7)]

FINAL = [
    Challenge("long_zero","static",duration=45.,pattern="hold",tilt=.04),
    Challenge("slope_zero","static",duration=30.,variant="slope",pattern="hold"),
    Challenge("random_joystick","combined",amplitude=.53,turn=2.1,stimulus_seed=309073,duration=18.),
    Challenge("random_brake","combined",amplitude=.65,turn=0.,stimulus_seed=488146,duration=16.),
    Challenge("s_turn","combined",amplitude=.44,turn=2.3,duration=13.,pattern="S"),
    Challenge("battery_fade","combined",amplitude=.38,turn=1.5,stimulus_seed=284196,duration=15.,change="fade",change_s=5.),
    Challenge("left_drive_drop","combined",amplitude=.37,turn=1.3,stimulus_seed=447007,duration=14.,change="step",change_s=5.2),
    Challenge("latency_jitter","combined",amplitude=.34,turn=1.6,stimulus_seed=353813,duration=16.,change="jitter",change_s=4.45),
    Challenge("payload_combo","combined",amplitude=.40,turn=1.7,stimulus_seed=776957,duration=14.,variant="payload",change="fade"),
    Challenge("contact_pitch","recovery",tilt=1.74,omega=0.,pattern="hold",duration=9.),
    Challenge("tipped_under_load","recovery",tilt=1.13,omega=1.8,pattern="hold",duration=8.,variant="dr2"),
    Challenge("long_switch","combined",amplitude=.42,turn=1.7,stimulus_seed=641383,duration=72.,change="mixed",change_s=8.),
    Challenge("seams_turn","combined",amplitude=.29,turn=.55,stimulus_seed=27849,duration=12.,variant="bumps",pattern="S"),
]

ENVELOPE = [Challenge(f"drive_d{delay}_b{bandwidth}","combined",amplitude=.36,turn=1.2,duration=10.,
                      delay=delay/1000,bandwidth=bandwidth,pattern="S")
            for delay in (2,5,9) for bandwidth in (80,180,380)]
ENVELOPE.extend(Task(f"push_{force}","impulse",amplitude=.23,push=force,tilt=.027)
                for force in (1.,2.5,4.,6.))

SUITES={"screen":SCREEN,"test":TEST,"sweep":SWEEP,"stress":STRESS,"transfer":TRANSFER,
        "val3":VALIDATION,"diag3":DIAGNOSTIC,"recovery":RECOVERY,"adapt":ADAPT,"periodic":PERIODIC,
        "final3":FINAL,"envelope":ENVELOPE,"endurance":ENDURANCE}
BASE={"screen":437681,"test":628011,"sweep":853102,"stress":911407,"transfer":701781,
      "val3":247278,"diag3":876542,"recovery":466341,"adapt":827331,"periodic":263915,
      "final3":980621,"envelope":538921,"endurance":749581}


def request(case,t):
    if not isinstance(case,Challenge):
        return command(case,t)
    t=np.asarray(t)
    raw=np.zeros((len(t),2),dtype=np.float32)
    active=(t>.55)&(t<case.duration-2.)
    if case.pattern=="pulse":
        raw[:,0]=active*case.amplitude
    if case.pattern=="S":
        raw[:,0]=active*case.amplitude
        raw[:,1]=active*case.turn*np.sin((t-.55)*2.4)
    if case.pattern=="random":
        rng=np.random.default_rng(case.stimulus_seed)
        edges=np.cumsum(rng.uniform(.29,1.28,384))
        impulses=rng.choice(np.array([-1.,-.65,0.,.65,1.]),(len(edges),2),p=[.20,.18,.24,.18,.20])
        i=np.searchsorted(edges,t-.55).clip(max=len(edges)-1)
        raw[:]=impulses[i]*np.array([case.amplitude,case.turn])*active[:,None]
    return raw
