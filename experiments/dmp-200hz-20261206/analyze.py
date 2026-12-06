"""Recompute native DMP, stopped-sensor and I2C metrics; Python standard library."""
import csv
import json
import math
import statistics as stats
from pathlib import Path

ROOT = Path(__file__).resolve().parent
result = {}
for path in sorted(ROOT.glob('*-imu.csv')):
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(path.open())]
    if len(rows) < 2:
        continue
    dt = [(b['us'] - a['us']) * 1e-6 for a, b in zip(rows, rows[1:])]
    derived, gyro = [], []
    for a, b, step in zip(rows, rows[1:], dt):
        q = [a[k] for k in ('qw', 'qx', 'qy', 'qz')]
        end = [b[k] for k in ('qw', 'qx', 'qy', 'qz')]
        if sum(x*y for x, y in zip(q, end)) < 0:
            end = [-v for v in end]
        d = [v-u for u, v in zip(q, end)]
        cross = [q[2]*d[3]-q[3]*d[2], q[3]*d[1]-q[1]*d[3], q[1]*d[2]-q[2]*d[1]]
        derived.append([2*(q[0]*d[i+1]-q[i+1]*d[0]-cross[i])/step for i in range(3)])
        gyro.append([b[k] for k in ('wx', 'wy', 'wz')])
    axes = []
    for i in range(3):
        x, y = [v[i] for v in gyro], [v[i] for v in derived]
        fit = stats.linear_regression(x, y)
        axes.append({'correlation': stats.correlation(x, y), 'slope': fit.slope,
                     'intercept_rad_s': fit.intercept, 'gyro_std_rad_s': stats.pstdev(x),
                     'gyro_peak_rad_s': max(map(abs, x))})
    result[path.stem] = {
        'samples': len(rows), 'hz': (rows[-1]['sequence']-rows[0]['sequence'])/sum(dt),
        'max_sequence_step': max(b['sequence']-a['sequence'] for a, b in zip(rows, rows[1:])),
        'dt_min_us': min(dt)*1e6, 'dt_max_us': max(dt)*1e6, 'axes_xyz': axes,
    }

lines = (ROOT/'qgyro-final.log').read_text().splitlines()
# Only the settled, motor-disabled IMU polling window. First boot/alignment is excluded.
passive = []
for line in lines:
    p = line.split()
    if len(p) == 20 and p[1] == 'DMP' and 40e6 <= float(p[2]) < 80e6:
        passive.append([float(v) for v in p[2:]])
if passive:
    first, last = passive[0], passive[-1]
    duration = (last[0]-first[0])*1e-6
    result['settled_stopped_sensor'] = {
        'duration_s': duration, 'hz': (last[1]-first[1])/duration,
        'new_fifo_resets': last[3]-first[3], 'new_bad_packets': last[4]-first[4],
        'new_dropped_packets': last[6]-first[6],
        'empty_queries_per_s': (last[5]-first[5])/duration,
        'gyro_std_rad_s': [stats.pstdev(r[i] for r in passive) for i in (15, 16, 17)],
        'quaternion_norm_max_error': max(abs(r[7]-1) for r in passive),
    }
start, end, timing = None, None, {}
for line in lines:
    p = line.split()
    if len(p) >= 3 and p[1:3] == ['TIMING', 'STARTED']:
        start = float(p[0])
    if len(p) >= 4 and p[1:4] == ['HOST', 'TIMING', 'END']:
        end = float(p[0])
    if len(p) == 9 and p[1] == 'TIMING':
        timing[p[2]] = dict(zip(('samples', 'mean_us', 'p50_bin_us', 'p99_bin_us', 'p999_bin_us', 'max_us'), map(float, p[3:])))
if start is not None and end is not None:
    duration = end-start
    result['timing'] = {'host_window_s': duration, 'metrics': timing}
    counts = [timing[k] for k in ('imu_count', 'imu_fifo')]
    result['timing']['imu_transfers_per_s'] = sum(v['samples'] for v in counts)/duration
    result['timing']['imu_submit_to_complete_fraction'] = sum(v['samples']*v['mean_us'] for v in counts)/duration/1e6

# Preserve RUN telemetry as CSV even when the test ends before dynamic TEST can start.
for name in ('qgyro-startup', 'qgyro-final'):
    records, header = [], None
    for line in (ROOT/(name+'.log')).read_text().splitlines():
        timestamp, _, payload = line.partition(' ')
        if payload.startswith('BEGIN ms,'):
            header = 'host_s,'+payload[6:]
        elif header and payload[:1].isdigit() and ',' in payload:
            records.append(timestamp+','+payload)
    if records:
        (ROOT/(name+'-run.csv')).write_text(header+'\n'+'\n'.join(records)+'\n')

# The restored-main hold is a recovery check, not a DMP acceptance result.
p = ROOT/'restored-main-hold.csv'
if p.exists():
    rows = list(csv.DictReader(p.open()))
    late = [r for r in rows if float(r['ms']) >= 10000]
    result['restored_main_hold'] = {
        'samples': len(rows), 'duration_s': float(rows[-1]['ms'])/1000,
        'late_speed_rms_mm_s': 1000*math.sqrt(stats.mean(float(r['speed'])**2 for r in late)),
        'late_odometry_pp_mm': 1000*(max(float(r['distance']) for r in late)-min(float(r['distance']) for r in late)),
        'saturated_samples': sum(int(r['saturated']) for r in rows),
    }

(ROOT/'metrics.json').write_text(json.dumps(result, indent=2, ensure_ascii=False)+'\n')
print(json.dumps(result, indent=2, ensure_ascii=False))
