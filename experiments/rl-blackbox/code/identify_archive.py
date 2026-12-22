"""Estimate current dynamics and bench ENC/current scaling from stored instrument logs."""
import csv
import json
from pathlib import Path
import os
import numpy as np
from scipy.optimize import least_squares

ROOT=Path(__file__).resolve().parents[1]
REPO=Path(os.getenv('FOCBAL_REPO',str(ROOT.parents[1])))
base=REPO/"experiments/dynamic-20261206/raw"
rows=json.loads((base/"current-metrics.json").read_text())
samples=[r for r in rows if r.get("axis")==1 and r.get("actual_pi_reference") is True
         and all(k in r for k in ("phase_deg","gain","frequency_hz"))]
out=[]
for r in samples:
    f=np.array(r["frequency_hz"]); obs=np.array(r["phase_deg"]);a=np.array(r["gain"])
    mask=np.isfinite(obs)&np.isfinite(a)&(f>0)
    w=2*np.pi*f[mask]
    def model(x):
        tau,latency,amp=x
        phase=-np.rad2deg(np.arctan(w*tau)+w*latency)
        gain=amp/np.sqrt(1+(w*tau)**2)
        return np.r_[(phase-obs[mask])/12.,(gain-a[mask])/.14]
    solved=least_squares(model,[.0004,.00025,1.],bounds=([.00002,0,.6],[.01,.008,1.4]))
    out.append(dict(run=r["run"],motor=r["motor"],tau_s=float(solved.x[0]),
                    latency_s=float(solved.x[1]),gain=float(solved.x[2]),
                    bandwidth_hz=r.get("bandwidth"),loss=float(np.mean(solved.fun**2))))
ds=[]
for p in sorted((REPO/"experiments/dob-20261206").glob("qualified-?-static.csv")):
    d=np.genfromtxt(p,delimiter=",",names=True)
    ds.append(dict(side=p.name,iq_rms_A=float(np.std(d["iq"])),
                   speed_rms_rad_s=float(np.std(d["speed"])),mean_step_us=float(np.diff(d["us"]).mean())))
payload=dict(q_axis=out,static_archive=ds,
             tau_median_s=float(np.median([x["tau_s"] for x in out])) if out else None,
             delay_median_s=float(np.median([x["latency_s"] for x in out])) if out else None,
             scope="Historical q-axis current and bench data; no estimate of free-body dynamics.")
(ROOT/"runs/actuator_identification.json").write_text(json.dumps(payload,indent=2))
print(json.dumps(payload,indent=2))
