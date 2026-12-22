#!/usr/bin/env python3
"""Where does the mission time go? Splits each run into phases, per swarm size.

Reads the 2 Hz telemetry the orchestrator writes for every run, and for each
moment classifies the whole swarm by its busiest drone:
  POLLINATING  at least one drone is flying to / descending on / brushing a flower
  SURVEY       no drone pollinating, at least one taking off / surveying / landing
  RETURN       drones flying home after their routes
  GROUND       every drone on the ground (waiting for routes, day change, charging)
If the 'fixed time per day' explanation is right, SURVEY + RETURN + GROUND stays
about the same for 2, 4 and 6 drones and only POLLINATING shrinks.

  python3 phase_breakdown.py                       # runs since 8 Dec 16:40
  python3 phase_breakdown.py --since 20261212_1100
Writes phase_breakdown.csv and phase_chart.png next to the telemetry.
"""
import argparse, csv, glob, os, re
from collections import defaultdict

TEL_DIR = os.path.expanduser('~/Desktop/FYP/mission_outputs/stage16')
GROUPS = {
    'POLLINATING': {'GOTO_FLOWER', 'DESCEND', 'BRUSH', 'ASCEND_GENTLE', 'RETREAT'},
    'SURVEY': {'TAKEOFF', 'SURVEY', 'HEIGHT_PROBE', 'RETURN_TO_BASE', 'LAND_SURVEY'},
    'RETURN': {'RTB', 'LAND_RTB', 'RTB_BATTERY'},
}
ORDER = ['POLLINATING', 'SURVEY', 'RETURN', 'GROUND']


def group_of(state):
    s = (state or '').split()[0] if state else ''
    for g, names in GROUPS.items():
        if s in names:
            return g
    return 'GROUND'


def analyse(path):
    rows = list(csv.DictReader(open(path)))
    if len(rows) < 10:
        return None
    n = len([k for k in rows[0] if re.fullmatch(r'D\d+_state', k)])
    t = [float(r['ts']) for r in rows]
    swarm = defaultdict(float)          # swarm-level time per group
    drone = defaultdict(float)          # summed drone-time per group
    for i in range(len(rows) - 1):
        dt = min(t[i + 1] - t[i], 2.0)  # skip gaps
        gs = [group_of(rows[i][f'D{d}_state']) for d in range(n)]
        for g in gs:
            drone[g] += dt
        for g in ORDER:                 # busiest group wins
            if g in gs or g == 'GROUND':
                swarm[g] += dt
                break
    days = {r['day'] for r in rows}
    return {'file': os.path.basename(path), 'drones': n, 'duration_s': t[-1] - t[0], 'days': len(days),
            **{f'swarm_{g}': swarm[g] for g in ORDER},
            **{f'drone_share_{g}': drone[g] / max(sum(drone.values()), 1e-9) for g in ORDER}}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--since', default='20261208_1640', help='YYYYMMDD_HHMM: first run to include')
    p.add_argument('--min-duration', type=float, default=900, help='skip runs shorter than this (s)')
    a = p.parse_args()
    res = []
    for f in sorted(glob.glob(os.path.join(TEL_DIR, 'telemetry_*.csv'))):
        m = re.search(r'(\d{8}_\d{4})', os.path.basename(f))
        if not m or m.group(1) < a.since:
            continue
        r = analyse(f)
        if r and r['duration_s'] >= a.min_duration:
            res.append(r)
    if not res:
        raise SystemExit('no runs found - check --since and the telemetry folder')

    print(f'{"file":44s} N  time(s) days | pollinating  survey  return  ground   (swarm seconds)')
    for r in res:
        print(f'{r["file"]:44s} {r["drones"]}  {r["duration_s"]:6.0f}  {r["days"]:3d} | '
              + '  '.join(f'{r["swarm_" + g]:9.0f}' for g in ORDER))
    print('\nmean per swarm size:')
    by = defaultdict(list)
    for r in res:
        by[r['drones']].append(r)
    summary = []
    for n in sorted(by):
        rs = by[n]
        mean = lambda k: sum(x[k] for x in rs) / len(rs)
        s = {'drones': n, 'runs': len(rs), 'duration_s': mean('duration_s'), 'days': mean('days'),
             **{g: mean('swarm_' + g) for g in ORDER}}
        s['not_pollinating'] = s['SURVEY'] + s['RETURN'] + s['GROUND']
        summary.append(s)
        print(f'  N={n} ({len(rs)} runs): total {s["duration_s"]:.0f} s = pollinating {s["POLLINATING"]:.0f} s '
              f'+ survey {s["SURVEY"]:.0f} + return {s["RETURN"]:.0f} + ground {s["GROUND"]:.0f} '
              f'-> time NOT pollinating {s["not_pollinating"]:.0f} s ({100 * s["not_pollinating"] / s["duration_s"]:.0f}%), '
              f'{s["days"]:.0f} days')

    out = os.path.join(TEL_DIR, 'phase_breakdown.csv')
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(res[0].keys()))
        w.writeheader(); w.writerows(res)
    try:
        import matplotlib; matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        cols = {'POLLINATING': '#002060', 'SURVEY': '#0070C0', 'RETURN': '#F6CC18', 'GROUND': '#A6A6A6'}
        fig, ax = plt.subplots(figsize=(7, 4))
        x = [f'{s["drones"]} drones' for s in summary]
        bottom = [0] * len(summary)
        for g in ORDER:
            v = [s[g] for s in summary]
            ax.bar(x, v, bottom=bottom, color=cols[g], label=g.lower(), width=0.55)
            bottom = [b + vv for b, vv in zip(bottom, v)]
        ax.set_ylabel('mission time (s)'); ax.legend(frameon=False, ncol=4, loc='upper center', bbox_to_anchor=(0.5, -0.08))
        ax.set_title('Where the mission time goes (mean of runs)')
        ax.spines[['top', 'right']].set_visible(False)
        fig.tight_layout(); fig.savefig(os.path.join(TEL_DIR, 'phase_chart.png'), dpi=200)
        print(f'\ncsv: {out}\nchart: {os.path.join(TEL_DIR, "phase_chart.png")}')
    except Exception as e:
        print(f'(no chart: {e})')


if __name__ == '__main__':
    main()
