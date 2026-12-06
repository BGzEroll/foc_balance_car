"""Summarize completed captures; positions/speeds are wheel/IMU estimates, not optical truth."""
from pathlib import Path
import json,re,sys
import numpy as np
root=Path(__file__).resolve().parent
for log,names in [('diagnostics-1k.log',['lift-1k']),('raw-bench-paged.log',['lift-1k-r3','lift-1k-r10'])]:
    index=0
    header=None;rows=[]
    for line in (root/log).read_text().splitlines():
        payload=line.split(' ',1)[1]
        if payload.startswith('BEGIN ms,'): header=payload[6:];rows=[]
        elif header and re.match(r'^\d+,',payload): rows.append(payload)
        elif header and payload.startswith('END '):
            (root/(names[index]+'.csv')).write_text(header+'\n'+'\n'.join(rows)+'\n')
            header=None;index+=1
            if index==len(names):break
results={}
paths=[root/name for name in sys.argv[1:]] if len(sys.argv)>1 else sorted(root.glob('*-1k-r*.csv'))
for path in paths:
    if path.name.endswith('-imu.csv') or path.stat().st_size==0:continue
    a=np.genfromtxt(path,delimiter=',',names=True)
    if a.size<10:continue
    # Settled hold window excludes first 5 seconds; dynamic uses active phase only.
    m=a['ms']>=5000 if path.name.startswith('hold') else np.ones(a.size,dtype=bool)
    b=a[m]; out={'samples':int(a.size),'duration_s':float(a['ms'][-1]/1000),'window_samples':int(b.size),
      'speed_rms_mm_s':float(np.sqrt(np.mean(b['speed']**2))*1000),
      'tracking_rmse_mm_s':float(np.sqrt(np.mean((b['speed']-b['ref_speed'])**2))*1000),
      'yaw_rate_rmse_rad_s':float(np.sqrt(np.mean((b['yaw_rate']-b['ref_yaw_rate'])**2))),
      'position_pp_mm':float(np.ptp(b['distance'])*1000),'pitch_pp_deg':float(np.ptp(b['pitch'])*180/np.pi),
      'current_rms_A':float(np.sqrt(np.mean((b['cmd_l']**2+b['cmd_r']**2)/2))),
      'saturation_fraction':float(np.mean(b['saturated']))}
    if 'dt_us' in a.dtype.names:
        out['control_dt_us_sampled_50hz']={'mean':float(np.mean(a['dt_us'])),'max':float(np.max(a['dt_us']))}
        active=a[a['phase']==1]
        out['active_tracking_rmse_mm_s']=float(np.sqrt(np.mean((active['speed']-active['ref_speed'])**2))*1000)
        out['active_yaw_rate_rmse_rad_s']=float(np.sqrt(np.mean((active['yaw_rate']-active['ref_yaw_rate'])**2)))
    results[path.stem]=out
(root/'control-metrics.json').write_text(json.dumps(results,indent=2)+'\n')
print(json.dumps(results,indent=2))
