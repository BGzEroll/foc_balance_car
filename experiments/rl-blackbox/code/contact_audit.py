"""Inspect actual solver contact coefficients, not just the material XML."""
import csv
import numpy as np
import mujoco as mj
from car_env import ROOT,model_xml,R

rows=[]
for scene in ("flat","slip","slope","grade_up","grade_down","dr1","grip_train","course"):
    m=mj.MjModel.from_xml_string(model_xml(scene))
    d=mj.MjData(m)
    d.qpos[2]=R/(1-2*m.geom_quat[0,2]**2)-.00010
    mj.mj_forward(m,d)
    tire=[]
    for j in range(d.ncon):
        c=d.contact[j]
        names=[mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,int(k)) for k in c.geom]
        if any(x and x.endswith("wheel_contact") for x in names):
            tire.append(float(c.friction[0]))
    assert tire,scene
    rows.append(dict(scene=scene,contacts=d.ncon,first_tire_mu=tire[0],
                     minimum_tire_mu=min(tire),max_tire_mu=max(tire),initial_z=float(d.qpos[2])))
assert rows[1]["first_tire_mu"]==.26
assert rows[2]["initial_z"]<.034
with (ROOT/"runs/contact_audit.csv").open("w",newline="") as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
print(rows)
