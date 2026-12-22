#!/usr/bin/env python3
"""
run_report.py - every Stage 17 run in one table (for the report and slides).

Reads mission_outputs/stage17/batch_summary.txt (every batch ever run, with
its seed and drone count) and writes:
  run_table.csv   one row per run: seed, drones, settings, status, flowers,
                  time, closest approach, episodes, duplicates, safety stats
  run_table.md    the same as a markdown table (latest run per setting and launch mode)
  scaling.csv     H_safety_filter Docker runs grouped by drone count (for O3)

Launch mode (pc / docker) comes from the batch header. Times from different
modes are never mixed: Docker runs Gazebo without a window and runs faster.
Batches started before the mode was logged count as pc.
  closest_approach.png, mission_time.png   if matplotlib is installed

    python3 run_report.py
"""
import csv, os, re, statistics, sys
from collections import OrderedDict, defaultdict

OUT = os.path.expanduser('~/Desktop/FYP/mission_outputs/stage17')
SUMMARY = os.path.join(OUT, 'batch_summary.txt')
LIMIT = 0.65
KEEP = ('A_baseline', 'H_safety_filter')   # the baseline and the working setting

def num(pat, text, cast=float):
    m = re.search(pat, text)
    return cast(m.group(1)) if m else None

def parse():
    runs, seed, drones, started, mode = [], None, None, '', 'pc'
    if not os.path.exists(SUMMARY):
        sys.exit(f'no {SUMMARY}')
    block = None
    for line in open(SUMMARY, errors='replace'):
        m = re.match(r'batch started (.*?)\s+seed=(-?\d+)\s+drones=(\d+)(?:\s+launch=(\w+))?', line)
        if m:
            started, seed, drones = m.group(1).strip(), int(m.group(2)), int(m.group(3))
            mode = m.group(4) or 'pc'
            continue
        m = re.match(r'--- (\S+)\s+\((.*?)\)\s+(.*)$', line.rstrip())
        if m:
            block = {'started': started, 'seed': seed, 'drones': drones, 'mode': mode, 'run': m.group(1),
                     'settings': m.group(2), 'status': m.group(3).strip(), 'text': ''}
            runs.append(block)
            continue
        if block is not None and line.startswith('   '):
            block['text'] += line
    rows = []
    for b in runs:
        if b['run'] not in KEEP:
            continue
        t = b['text']
        ok = b['status'].startswith('finished')
        r = OrderedDict(
            started=b['started'], launch=b['mode'], seed=b['seed'], drones=b['drones'], run=b['run'], settings=b['settings'],
            status=b['status'],
            pollinated=num(r'pollinated:\s*(\d+)', t, int) if ok else None,
            duration_s=num(r'duration:\s*([\d.]+)', t) if ok else None,
            closest_m=num(r'overall minimum separation:\s*([\d.]+)', t),
            episodes_under_1m=num(r'violation episodes[^:]*:\s*(\d+)', t, int),
            duplicate_pairs=num(r'event pairs closer than 0\.5 m:\s*(\d+)', t, int),
            gate_holds=num(r'height gate:.*?holds=(\d+)', t, int),
            yield_waits=num(r'cruise yield: on, yields=(\d+)', t, int),
            filter_avoid_s=num(r'safety filter:.*?avoiding for ([\d.]+) s', t),
            filter_boxed_in=num(r'boxed-in events=(\d+)', t, int))
        r['meets_limit'] = None if r['closest_m'] is None else ('yes' if r['closest_m'] >= LIMIT else 'no')
        rows.append(r)
    return rows

def main():
    rows = parse()
    if not rows:
        sys.exit('no runs found in batch_summary.txt')
    with open(os.path.join(OUT, 'run_table.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    latest = OrderedDict()
    for r in rows:
        if r['status'].startswith('finished'):
            latest[(r['launch'], r['run'], r['seed'], r['drones'])] = r
    md = ['| Launch | Run | Seed | Drones | Flowers | Time (s) | Closest (m) | Episodes < 1 m | Repeats | Meets 0.65 m |',
          '|---|---|---|---|---|---|---|---|---|---|']
    for r in sorted(latest.values(), key=lambda r: (r['launch'] != 'docker', r['drones'], r['run'], r['seed'])):
        md.append(f"| {r['launch']} | {r['run']} | {r['seed']} | {r['drones']} | {r['pollinated']} | {r['duration_s']:.0f} | "
                  f"{r['closest_m']:.2f} | {r['episodes_under_1m']} | {r['duplicate_pairs']} | {r['meets_limit']} |")
    open(os.path.join(OUT, 'run_table.md'), 'w').write('\n'.join(md) + '\n')
    print('\n'.join(md))

    # scaling: H runs grouped by drone count
    by_n = defaultdict(list)
    for r in latest.values():
        if r['run'] == 'H_safety_filter' and r['launch'] == 'docker':
            by_n[r['drones']].append(r)
    if by_n:
        sc = []
        for n in sorted(by_n):
            rs = by_n[n]
            def mean(k): 
                v = [x[k] for x in rs if x[k] is not None]
                return round(statistics.mean(v), 2) if v else None
            def sd(k):
                v = [x[k] for x in rs if x[k] is not None]
                return round(statistics.stdev(v), 2) if len(v) > 1 else None
            sc.append(OrderedDict(drones=n, runs=len(rs), seeds=' '.join(str(x['seed']) for x in rs),
                                  pollinated_mean=mean('pollinated'), duration_mean_s=mean('duration_s'),
                                  duration_sd_s=sd('duration_s'), closest_min_m=min(x['closest_m'] for x in rs)))
        base = next((x['duration_mean_s'] for x in sc if x['drones'] == min(by_n)), None)
        for x in sc:
            x['speedup_vs_smallest'] = round(base / x['duration_mean_s'], 2) if base and x['duration_mean_s'] else None
        with open(os.path.join(OUT, 'scaling.csv'), 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(sc[0].keys())); w.writeheader(); w.writerows(sc)
        print('\nscaling (H_safety_filter, Docker runs only):')
        for x in sc: print('  ', dict(x))

    try:
        import matplotlib; matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('\n(matplotlib not installed: charts skipped. sudo apt install python3-matplotlib)')
        return
    lv = [r for r in latest.values() if r['drones'] == 6 and r['launch'] == 'docker']
    lv.sort(key=lambda r: (r['run'], r['seed']))
    if lv:
        names = [f"{r['run'].split('_')[0]}\nseed {r['seed']}" for r in lv]
        cols = ['#002060' if r['meets_limit'] == 'yes' else '#C00000' for r in lv]
        fig, ax = plt.subplots(figsize=(max(6, 0.9 * len(lv)), 3.6), dpi=200)
        ax.bar(range(len(lv)), [r['closest_m'] for r in lv], color=cols)
        ax.axhline(LIMIT, ls='--', color='#595959'); ax.text(len(lv) - 0.5, LIMIT + 0.02, f'limit {LIMIT} m', ha='right', fontsize=8)
        ax.set_xticks(range(len(lv))); ax.set_xticklabels(names, fontsize=7)
        ax.set_ylabel('closest approach (m)'); ax.set_title('Closest approach per run (6 drones, Docker)', loc='left', fontsize=10)
        for s in ('top', 'right'): ax.spines[s].set_visible(False)
        fig.tight_layout(); fig.savefig(os.path.join(OUT, 'closest_approach.png'))
        fig, ax = plt.subplots(figsize=(max(6, 0.9 * len(lv)), 3.6), dpi=200)
        ax.bar(range(len(lv)), [r['duration_s'] for r in lv], color='#002060')
        ax.set_xticks(range(len(lv))); ax.set_xticklabels(names, fontsize=7)
        ax.set_ylabel('mission time (s)'); ax.set_title('Mission time per run (6 drones, Docker)', loc='left', fontsize=10)
        for s in ('top', 'right'): ax.spines[s].set_visible(False)
        fig.tight_layout(); fig.savefig(os.path.join(OUT, 'mission_time.png'))
        print(f'\ncharts: {OUT}/closest_approach.png, mission_time.png')

if __name__ == '__main__':
    main()
