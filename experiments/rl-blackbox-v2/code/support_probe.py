"""Check settled chassis support and whether bounded forward/reverse Iq can unload it."""
import csv
import itertools
import numpy as np
import torch as t
from plant import ROOT,StageCar
from tasks import STRESS


def main():
    t.set_num_threads(1)
    t.manual_seed(911417)
    settings=list(itertools.product((2.,3.,4.),(.10,.25,.50),(-1.,1.)))
    task=next(s for s in STRESS if s.name=="rest_contact")
    env=StageCar(len(settings),"cpu",task=task)
    param=t.tensor(settings)
    initial=env.q.clone()
    sign=initial[:,5].sign()
    data=[]
    for j in range(round(1.15/env.dt)):
        action=((j*env.dt<param[:,1])*param[:,0]*param[:,2]*sign/4)[:,None].repeat(1,2)
        _,_,_,_,_,rec=env.step(action)
        data.append(rec.clone())
    trace=t.stack(data).transpose(0,1).numpy()
    rows=[]
    for setting,rec,pose in zip(settings,trace,initial.numpy()):
        amp,duration,direction=setting
        p=2*np.arctan2(rec[:,19],rec[:,17]);contact=rec[:,31]>.5
        rows.append(dict(iq_per_motor_A=amp,pulse_s=duration,sign_relative_to_initial_pitch=direction,
             initial_deg=float(np.degrees(2*np.arctan2(pose[5],pose[3]))),
             contact_first_sample=int(contact[0]),contact_fraction=float(contact.mean()),
             min_abs_body_angle_deg=float(np.degrees(np.abs(p).min())),
             reached_upright=int((np.abs(p)<.35).any())))
    with (ROOT/"runs/support_probe.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    np.savez_compressed(ROOT/"runs/support_probe.npz",dt=env.dt,trace=trace,initial_qpos=initial.numpy())


if __name__=="__main__":main()
