"""Index completed physical trials and measured timing blocks from the saved logs."""
import csv
import json
from pathlib import Path

root = Path(__file__).resolve().parent
raw = root / 'raw'
ends = []
for line in (raw / 'final.log').read_text().splitlines():
    if ' TEST_END ' in line:
        stamp, _, reason = line.split(' ', 2)
        ends.append((float(stamp), reason))

results = []
for case in csv.DictReader((root / 'test-matrix.csv').open()):
    path = raw / ('final-' + case['name'] + '.csv')
    rows = list(csv.DictReader(path.open()))
    last = float(rows[-1]['host_s'])
    end = next((reason for stamp, reason in ends if 0 <= stamp - last < 1), None)
    results.append(dict(name=case['name'], command=case['command'],
                        samples=len(rows), seconds=float(rows[-1]['ms']) / 1000,
                        end=end, saturated_samples=sum(int(r['saturated']) for r in rows),
                        voltage_min=min(float(r['voltage']) for r in rows)))
(raw / 'completed-matrix.json').write_text(json.dumps(results, indent=2))

blocks = []
for name in ['baseline', 'optimized', 'final']:
    block = None
    for line in (raw / (name + '.log')).read_text().splitlines():
        if ' TIMING xfer_l ' in line:
            block = dict(log=name, host_s=float(line.split()[0]), metrics={})
            blocks.append(block)
        if block is not None and ' TIMING ' in line:
            fields = line.split()
            if len(fields) == 9:
                block['metrics'][fields[2]] = dict(zip(
                    ['count', 'mean_us', 'p50_us', 'p99_us', 'p999_us', 'max_us'],
                    map(float, fields[3:])))
(raw / 'timing-blocks.json').write_text(json.dumps(blocks, indent=2))
print('Final matrix:', len(results), 'cases,', sum(x['samples'] for x in results),
      'samples,', round(sum(x['seconds'] for x in results), 3), 'seconds')
print('Completion:', {x['end'] for x in results},
      'saturation samples:', sum(x['saturated_samples'] for x in results))
