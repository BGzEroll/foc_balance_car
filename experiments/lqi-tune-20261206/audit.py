"""Verify the recorded final matrix and export its evidence manifest."""
import csv, hashlib, json, math
from pathlib import Path
root=Path(__file__).resolve().parent
log=(root/'final-uart.log').read_text().splitlines()
ends=[float(line.split()[0]) for line in log if line.endswith('TEST_END complete_holding')]
result=[]
for test in json.loads((root/'final-batch.json').read_text()):
    path=root/(test['name']+'.csv');rows=list(csv.DictReader(path.open()))
    _,kind,amp,freq,reps=test['command'].split();kind=int(kind);freq=float(freq);reps=int(reps)
    duration=(reps*20 if kind==0 else reps*6 if kind in (1,3,6,7,8) else reps/freq)+5
    times=[float(r['ms'])/1000 for r in rows]
    assert times[-1]>=duration-.021, (path.name,'incomplete')
    assert all(b>a for a,b in zip(times,times[1:])), (path.name,'timestamps')
    assert all(math.isfinite(float(v)) for r in rows for v in r.values()), path.name
    last=float(rows[-1]['host_s'])
    assert any(0<=end-last<.2 for end in ends), (path.name,'no normal completion')
    result.append(dict(name=path.name,command=test['command'],seconds=times[-1],samples=len(rows),
        first_host_s=float(rows[0]['host_s']),last_host_s=last,
        saturated_samples=sum(int(r['saturated']) for r in rows),
        current_peak_A=max(abs(float(r[key])) for r in rows for key in ('cmd_l','cmd_r')),
        pitch_peak_deg=max(abs(float(r['pitch'])) for r in rows)*180/math.pi,
        dt_max_us=max(int(r['dt_us']) for r in rows),
        sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
(root/'final-manifest.json').write_text(json.dumps(result,indent=2)+'\n')
print('Verified',len(result),'completed tests,',round(sum(r['seconds'] for r in result),3),'s,',
      sum(r['samples'] for r in result),'samples;',sum(r['saturated_samples'] for r in result),'saturated samples')
