import csv, pathlib, sys, statistics, math
for name in sys.argv[1:]:
 p=pathlib.Path(name);r=[{k:float(v) for k,v in row.items()} for row in csv.DictReader(p.open())]
 if not r:continue
 print(p.stem,'seconds',r[-1]['ms']/1000,'rms_v',round(math.sqrt(statistics.mean((x['speed']-x['ref_speed'])**2 for x in r)),4),'v_peak',round(max(abs(x['speed']) for x in r),4),'pitch_deg',round(max(abs(x['pitch']) for x in r)*180/math.pi,1),'sat',sum(x['saturated'] for x in r))
