#!/usr/bin/env python3
"""
violations_report.py - which phases were the drones in when they got too close?

Reads the latest separation_*.csv (from separation_monitor.py) and the latest
telemetry_*.csv (from the orchestrator) and prints one line per violation
episode: when it started, how long it lasted, the closest distance, the pair,
and what each of the two drones was doing (state + altitude) at that moment.

    python3 violations_report.py
    python3 violations_report.py SEPARATION.csv TELEMETRY.csv      # explicit files
"""
import bisect, csv, glob, os, sys

SEP_DIRS = ['~/Desktop/FYP/mission_outputs/stage17', '~/Desktop/FYP/mission_outputs/stage16']
TEL_DIRS = ['~/Desktop/FYP/mission_outputs/stage17', '~/Desktop/FYP/mission_outputs/stage16']

def latest(pattern, dirs):
    files = []
    for d in dirs:
        files += glob.glob(os.path.join(os.path.expanduser(d), pattern))
    return max(files, key=os.path.getmtime) if files else None

def main():
    sep = sys.argv[1] if len(sys.argv) > 2 else latest('separation_2*.csv', SEP_DIRS)
    tel = sys.argv[2] if len(sys.argv) > 2 else latest('telemetry_*.csv', TEL_DIRS)
    if not sep or not tel:
        sys.exit('could not find a separation CSV and a telemetry CSV; pass them as arguments')
    print('separation:', sep); print('telemetry: ', tel)

    with open(tel) as f:
        rows = list(csv.DictReader(f))
    tts = [float(r['ts']) for r in rows]

    def at(ts, d):
        i = min(max(bisect.bisect_left(tts, ts), 0), len(rows) - 1)
        r = rows[i]
        try:
            return f"{r[f'D{d}_state']} z={float(r[f'D{d}_z']):.1f}", r['day']
        except KeyError:
            return '?', '?'

    eps, cur = [], None
    with open(sep) as f:
        for r in csv.DictReader(f):
            ts, dist, a, b, v = float(r['ts']), float(r['min_dist_m']), int(r['drone_a']), int(r['drone_b']), int(r['violating'])
            if v:
                if cur is None:
                    cur = {'t0': ts, 't1': ts, 'min': dist, 'a': a, 'b': b}
                else:
                    cur['t1'] = ts
                    if dist < cur['min']:
                        cur.update(min=dist, a=a, b=b)
            elif cur is not None:
                eps.append(cur); cur = None
    if cur: eps.append(cur)

    print(f"\n{len(eps)} violation episode(s)\n")
    print("times are seconds since the telemetry log started (same clock as the telemetry CSV)")
    print(f"{'day':>3} {'mission s':>9} {'dur s':>6} {'min m':>6}  pair   state of first drone / second drone (at closest start)")
    t_ref = tts[0] if tts else (eps[0]['t0'] if eps else 0)   # mission time (telemetry start)
    for e in eps:
        sa, day = at(e['t0'], e['a']); sb, _ = at(e['t0'], e['b'])
        print(f"{day:>3} {e['t0'] - t_ref:9.1f} {e['t1'] - e['t0'] + 0.2:6.1f} {e['min']:6.2f}  D{e['a']}-D{e['b']}  {sa}  /  {sb}")

if __name__ == '__main__':
    main()
