"""Separate progress through the mapped course from the RMS tracking threshold."""
from pathlib import Path
import csv
import numpy as np

run=Path(__file__).resolve().parents[1]/"runs"
data=[]
for p in sorted(run.glob("*.npz")):
    with np.load(p) as z:
        if "14" not in z:continue
        for i,row in enumerate(z["14"]):
            q=row[:,14];valid=np.flatnonzero(np.isfinite(q))
            if not len(valid): continue
            a=row[valid]
            data.append(dict(method=p.stem,repeat=i,final_world_x_m=float(a[-1,14]),
                             farthest_world_x_m=float(a[:,14].max()),
                             desired_displacement_m=float(a[:,0].sum()*z["dt"]),
                             reached_slip_start=int(a[:,14].max()>=1.03),
                             cleared_slip_end=int(a[:,14].max()>=1.37)))
with (run/"course_progress.csv").open("w",newline="") as out:
    writer=csv.DictWriter(out,fieldnames=list(data[0]));writer.writeheader();writer.writerows(data)
