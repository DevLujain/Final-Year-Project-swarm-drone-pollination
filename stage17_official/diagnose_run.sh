#!/usr/bin/env bash
# diagnose_run.sh - why did a run stall or time out?   Usage: bash diagnose_run.sh [RUN_NAME]
# Prints: machine state, errors in the logs, how each drone progressed through the day,
# and how many flowers were pollinated and when. Paste the whole output to Claude.
set +u
RUN="${1:-C_layers_vfirst}"
OUT17="$HOME/Desktop/FYP/mission_outputs/stage17"
OUT16="$HOME/Desktop/FYP/mission_outputs/stage16"

echo "=== 1. machine state now"
uptime; uptime -s | sed 's/^/booted: /'
free -m | head -2
df -h "$HOME" | tail -1
command -v nvidia-smi >/dev/null && nvidia-smi --query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu --format=csv,noheader
echo "leftover processes:"; ps aux | grep -E "gz sim|gz-sim|Drone_Controller|perception_node|mission_orchestrator|bloom_world|separation_monitor|ros_gz_bridge" | grep -v grep | awk '{print $11,$12,$13}' || true

echo; echo "=== 2. batch header + this run's block"
grep -E "batch started" "$OUT17/batch_summary.txt" | tail -3
sed -n "/--- $RUN/,/distinct physical/p" "$OUT17/batch_summary.txt" | tail -9

echo; echo "=== 3. errors in the logs of this run"
for f in "$OUT17/launch_$RUN.log" "$OUT17/monitor_$RUN.log" "$OUT17/finish_$RUN.log"; do
  [ -f "$f" ] || { echo "(missing $f)"; continue; }
  echo "--- $(basename "$f")  ($(wc -l < "$f") lines)"
  grep -iE "error|traceback|exception|failed|fatal|cannot|refused|timed out|not found|killed" "$f" | sort | uniq -c | sort -rn | head -12
done
echo "--- last 15 lines of launch log"; tail -15 "$OUT17/launch_$RUN.log" 2>/dev/null

echo; echo "=== 4. how the drones progressed (newest telemetry + pollination file)"
python3 - "$OUT16" <<'PYEOF'
import csv, glob, os, sys, collections
d = sys.argv[1]
tel = max(glob.glob(d + '/telemetry_stage16_*.csv'), key=os.path.getmtime, default=None)
pol = max(glob.glob(d + '/pollination_stage16_*.csv'), key=os.path.getmtime, default=None)
if tel:
    rows = list(csv.DictReader(open(tel)))
    print(os.path.basename(tel), len(rows), 'rows')
    if rows:
        t0 = float(rows[0]['ts']); t1 = float(rows[-1]['ts'])
        print('telemetry length: %.0f s' % (t1 - t0))
        days = collections.OrderedDict()
        for r in rows: days.setdefault(r.get('day', '?'), []).append(float(r['ts']) - t0)
        for k, v in days.items(): print('  day %-3s from %6.0f s to %6.0f s' % (k, v[0], v[-1]))
        n = len([c for c in rows[0] if c.endswith('_state')])
        for i in range(n):
            st = [r.get(f'D{i}_state', '') for r in rows]
            cnt = collections.Counter(st).most_common(4)
            last = max((j for j in range(1, len(st)) if st[j] != st[j-1]), default=0)
            print(f'  D{i}: last state change at {float(rows[last]["ts"])-t0:6.0f} s, final={st[-1]}, top={cnt}')
else:
    print('no telemetry file')
if pol:
    rows = list(csv.DictReader(open(pol)))
    print(os.path.basename(pol), '->', len(rows), 'pollination events', '(', os.path.getmtime(pol) and __import__("time").ctime(os.path.getmtime(pol)), ')')
else:
    print('no pollination file')
PYEOF
echo; echo "=== 5. newest files in the mission folder"
ls -lt --time-style=long-iso "$OUT16" | head -6
