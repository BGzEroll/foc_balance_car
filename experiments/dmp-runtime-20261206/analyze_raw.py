"""DMP gyro versus direct sensor registers; needs numpy. Host timestamps are read-completion times."""
import json
import io
import sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
results={}
paths=[ROOT/name for name in sys.argv[1:]] if len(sys.argv)>1 else sorted(ROOT.glob('raw-*-imu.csv'))
for path in paths:
 lines=path.read_text().splitlines();good=[lines[0]]+[line for line in lines[1:] if len(line.split(','))==15]
 excluded=len(lines)-len(good)
 a=np.genfromtxt(io.StringIO('\n'.join(good)),delimiter=',',names=True)
 if a.size<100 or 'raw_us' not in a.dtype.names or np.any(a['raw_us']==0):continue
 t=a['us']*1e-6;tr=a['raw_us']*1e-6
 out={'samples':a.size,'malformed_rows_excluded':excluded,'raw_after_fifo_us':{'median':float(np.median((tr-t)*1e6)),'max':float(np.max((tr-t)*1e6))},'axes':[]}
 for axis in 'xyz':
  y=a['w'+axis];raw=a['raw_w'+axis]
  # Positive lag means DMP follows the direct register signal. Use only overlapping interior times.
  valid=(t>=max(t[0],tr[0])+.05)&(t<=min(t[-1],tr[-1])-.05)
  lags=np.arange(-.030,.03001,.00025);fits=[]
  for lag in lags:
   x=np.interp(t[valid]-lag,tr,raw)
   design=np.column_stack([x,np.ones(x.size),t[valid]-np.mean(t[valid])])
   coef=np.linalg.lstsq(design,y[valid],rcond=None)[0]
   residual=y[valid]-design@coef
   fits.append((np.mean(residual**2),coef,np.corrcoef(x,y[valid])[0,1]))
  i=int(np.argmin([r[0] for r in fits]));mse,coef,corr=fits[i]
  out['axes'].append({'axis':axis,'gyro_std':float(np.std(y)),'raw_std':float(np.std(raw)),
   'best_lag_ms':float(lags[i]*1000),'slope':float(coef[0]),'offset':float(coef[1]),'bias_slope_per_s':float(coef[2]),
   'correlation':float(corr),'residual_rms':float(np.sqrt(mse))})
 results[path.stem]=out
(ROOT/'raw-metrics.json').write_text(json.dumps(results,indent=2)+'\n')
print(json.dumps(results,indent=2))
