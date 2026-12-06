"""Recompute the experiment metrics with Python's standard library."""
import csv,json,math,statistics
from pathlib import Path
root=Path(__file__).resolve().parent
rms=lambda values:math.sqrt(statistics.mean(x*x for x in values))
result={}
for path in sorted(root.glob('*.csv')):
 rows=list(csv.DictReader(path.open()))
 if not rows or 'phase' not in rows[0]:continue
 cols={key:[float(row[key]) for row in rows] for key in rows[0]}
 active=[i for i,p in enumerate(cols['phase']) if p==1]
 late=[i for i,t in enumerate(cols['ms']) if t>=10000]
 result[path.stem]={
  'samples':len(rows),'duration_s':(cols['ms'][-1]-cols['ms'][0])/1000,
  'speed_rmse_m_s':rms([a-b for a,b in zip(cols['speed'],cols['ref_speed'])]),
  'speed_peak_m_s':max(map(abs,cols['speed'])),
  'pitch_peak_deg':max(map(abs,cols['pitch']))*180/math.pi,
  'yaw_rate_rmse_rad_s':rms([a-b for a,b in zip(cols['yaw_rate'],cols['ref_yaw_rate'])]),
  'saturated_samples':sum(cols['saturated']),
  'dt_min_us':min(cols['dt_us']),'dt_max_us':max(cols['dt_us']),
  'late_speed_rms_mm_s':1000*rms([cols['speed'][i] for i in late]) if late else None,
  'late_position_pp_mm':1000*(max(cols['distance'][i] for i in late)-min(cols['distance'][i] for i in late)) if late else None,
 }
# First boot passive quaternion capture: exclude motor alignment and DMP settling.
a=[]
for line in (root/'dmp-test.log').read_text().splitlines():
 p=line.split()
 if len(p)==20 and p[1]=='DMP' and float(p[2])>=40e6:a.append([float(v) for v in p[2:]])
if a:
 seconds=(a[-1][0]-a[0][0])*1e-6
 result['passive']={'duration_s':seconds,'dmp_hz':(a[-1][1]-a[0][1])/seconds,
  'fifo_resets_during_window':a[-1][3]-a[0][3], 'bad_packets':a[-1][4]-a[0][4],
  'dropped_packets':a[-1][6]-a[0][6],
  'q_norm_error_max':max(abs(r[7]-1) for r in a),
  'body_rate_std_rad_s':[statistics.pstdev(r[i] for r in a) for i in (15,16,17)],
  'yaw_endpoint_drift_deg_min':(a[-1][14]-a[0][14])*180/math.pi/seconds*60}
# Native 200 Hz two-second captures, including wheel-vibration probes.
for path in sorted(root.glob('*-imu.csv')):
 rows=list(csv.DictReader(path.open()))
 if len(rows)<2:continue
 t=[int(r['us']) for r in rows];seq=[int(r['sequence']) for r in rows]
 result[path.stem]={'samples':len(rows),'dmp_hz':(seq[-1]-seq[0])*1e6/(t[-1]-t[0]),
  'max_sequence_step':max(b-a for a,b in zip(seq,seq[1:])),
  'dt_min_us':min(b-a for a,b in zip(t,t[1:])), 'dt_max_us':max(b-a for a,b in zip(t,t[1:])),
  'body_rate_std_rad_s':[statistics.pstdev(float(r[k]) for r in rows) for k in ('wx','wy','wz')],
  'body_rate_peak_rad_s':[max(abs(float(r[k])) for r in rows) for k in ('wx','wy','wz')],
  'encoder_speed_peak_rad_s':[max(abs(float(r[k])) for r in rows) for k in ('wheel_l','wheel_r')]}
(root/'metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(result,ensure_ascii=False,indent=2))
