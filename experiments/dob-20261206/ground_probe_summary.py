"""Summarize passive ground captures; disturbance is encoder-signed amperes."""
import csv
import json
import math
from pathlib import Path

root = Path(__file__).resolve().parent
result = []
for path in sorted(root.glob('floor-*-dob.csv')):
    rows = list(csv.DictReader(path.open()))
    compensation = [0.25 * float(row['disturbance']) for row in rows]
    result.append(dict(
        name=path.name, samples=len(rows), seconds=float(rows[-1]['us']) / 1e6,
        compensation_rms_A=math.sqrt(sum(x*x for x in compensation)/len(rows)),
        compensation_peak_A=max(map(abs, compensation)),
        limited_fraction=sum(abs(x)>=0.35 for x in compensation)/len(rows)))
(root/'ground-probe-summary.json').write_text(json.dumps(result, indent=2)+'\n')
print(json.dumps(result, indent=2))
