"""Live summaries; final metrics are recomputed by MATLAB analyze.m."""
import csv,math,statistics,sys
from pathlib import Path
root=Path(__file__).resolve().parent
for name in sys.argv[1:]:
    rows=list(csv.DictReader((root/(name+'.csv')).open()))
    t=[float(r['ms'])/1000 for r in rows]
    v=[float(r['speed']) for r in rows];ref=[float(r['ref_speed']) for r in rows]
    rms=lambda a:math.sqrt(sum(x*x for x in a)/len(a))
    responses=[];brakes=[]
    for i in range(1,len(rows)):
        if abs(ref[i])>.01 and abs(ref[i-1])<.001:
            hit=next((j for j in range(i,min(i+100,len(rows))) if v[j]*math.copysign(1,ref[i])>=abs(ref[i])*.5),None)
            if hit is not None:responses.append(t[hit]-t[i])
        if abs(ref[i])<.001 and abs(ref[i-1])>.01:
            hit=next((j for j in range(i,min(i+100,len(rows)-1)-15+1) if all(abs(x)<.02 for x in v[j:j+16])),None)
            if hit is not None:brakes.append(t[hit]-t[i])
    late=[r for r in rows if float(r['ms'])>=10000]
    print(name,'n',len(rows),'rmse',round(rms([a-b for a,b in zip(v,ref)]),5),'peak',round(max(map(abs,v)),4),
          't50',round(statistics.median(responses),3) if responses else None,
          'brake',round(statistics.median(brakes),3) if brakes else None,
          'pitch_deg',round(max(abs(float(r['pitch'])) for r in rows)*180/math.pi,2),
          'late_rms_mm_s',round(1000*rms([float(r['speed']) for r in late]),3) if late else None,
          'pos_pp_mm',round(1000*(max(float(r['distance']) for r in late)-min(float(r['distance']) for r in late)),2) if late else None)
