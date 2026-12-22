#!/usr/bin/env python3
"""
event_trace.py - what happened just before each close approach under the limit?

For every separation episode whose closest distance is under LIMIT (0.65 m),
prints both drones second by second from 20 s before to 3 s after the closest
moment: state, height, horizontal gap and 3D distance. Times are seconds since
the telemetry log started.

    python3 event_trace.py                          # latest run
    python3 event_trace.py SEPARATION.csv TELEMETRY.csv
"""
import bisect, csv, glob, math, os, sys

LIMIT = 0.65
DIRS = ['~/Desktop/FYP/mission_outputs/stage17', '~/Desktop/FYP/mission_outputs/stage16']

def latest(pattern):
    files = []
    for d in DIRS:
        files += glob.glob(os.path.join(os.path.expanduser(d), pattern))
    return max(files, key=os.path.getmtime) if files else None

sep = sys.argv[1] if len(sys.argv) > 2 else latest('separation_2*.csv')
tel = sys.argv[2] if len(sys.argv) > 2 else latest('telemetry_*.csv')
if not sep or not tel:
    sys.exit('need a separation CSV and a telemetry CSV')
print('separation:', sep); print('telemetry: ', tel)

rows = list(csv.DictReader(open(tel)))
tts = [float(r['ts']) for r in rows]
t0 = tts[0]

# episodes from the separation log (violating = under the 1.0 m comfort threshold)
eps, cur = [], None
for r in csv.DictReader(open(sep)):
    ts, dist, a, b, v = float(r['ts']), float(r['min_dist_m']), int(r['drone_a']), int(r['drone_b']), int(r['violating'])
    if v:
        if cur is None:
            cur = {'tmin': ts, 'min': dist, 'a': a, 'b': b}
        elif dist < cur['min']:
            cur.update(tmin=ts, min=dist, a=a, b=b)
    elif cur is not None:
        eps.append(cur); cur = None
if cur:
    eps.append(cur)
bad = [e for e in eps if e['min'] < LIMIT]
print(f"\n{len(eps)} episodes under 1.0 m, {len(bad)} under the {LIMIT} m limit\n")

def row_at(ts):
    return rows[min(max(bisect.bisect_left(tts, ts), 0), len(rows) - 1)]

for e in bad:
    a, b = e['a'], e['b']
    print(f"=== {e['min']:.2f} m between D{a} and D{b} at {e['tmin'] - t0:.1f} s (day {row_at(e['tmin'])['day']})")
    print(f"{'time s':>7}  {'D'+str(a)+' state':<22} {'z':>4}   {'D'+str(b)+' state':<22} {'z':>4}  {'gap_xy':>6} {'dist3d':>6}")
    t = e['tmin'] - 20.0
    while t <= e['tmin'] + 3.0:
        r = row_at(t)
        try:
            ax, ay, az = float(r[f'D{a}_x']), float(r[f'D{a}_y']), float(r[f'D{a}_z'])
            bx, by, bz = float(r[f'D{b}_x']), float(r[f'D{b}_y']), float(r[f'D{b}_z'])
        except (KeyError, ValueError):
            t += 1.0; continue
        gxy = math.hypot(ax - bx, ay - by)
        d3 = math.sqrt(gxy ** 2 + (az - bz) ** 2)
        mark = '  <-- closest' if abs(t - e['tmin']) < 0.5 else ''
        print(f"{float(r['ts']) - t0:7.1f}  {r[f'D{a}_state']:<22} {az:4.1f}   {r[f'D{b}_state']:<22} {bz:4.1f}  {gxy:6.2f} {d3:6.2f}{mark}")
        t += 1.0
    print()
