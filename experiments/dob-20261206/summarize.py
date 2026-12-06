import csv,json,pathlib,math
root=pathlib.Path(__file__).resolve().parent
out=[]
for p in sorted(root.glob('*.csv')):
 with p.open() as f:
  rows=list(csv.DictReader(f))
 if not rows or 'us' not in rows[0]:continue
 data=[{k:float(v) for k,v in r.items()} for r in rows]
 use=[r for r in data if r['us']>=80000]
 rms=lambda k:math.sqrt(sum(r[k]**2 for r in use)/len(use))
 out.append(dict(name=p.name,samples=len(data),duration_us=data[-1]['us'],speed_rms=rms('speed'),disturbance_rms_A=rms('disturbance'),
                 disturbance_peak_A=max(abs(r['disturbance']) for r in use),compensation_clip_fraction=sum(abs(r['disturbance'])*.25>=.35 for r in use)/len(use)))
(root/'capture-summary.json').write_text(json.dumps(out,indent=2))
