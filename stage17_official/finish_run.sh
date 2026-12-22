#!/usr/bin/env bash
# finish_run.sh - stop a Stage 17 mission cleanly and print every stat in one go.
# Usage:   bash finish_run.sh
# Output is also saved to ~/Desktop/FYP/mission_outputs/stage17/run_stats_<time>.txt
set +u
S17="$HOME/Desktop/FYP/stage17"
OUT16="$HOME/Desktop/FYP/mission_outputs/stage16"
OUT17="$HOME/Desktop/FYP/mission_outputs/stage17"
mkdir -p "$OUT17"
REPORT="$OUT17/run_stats_$(date +%Y%m%d_%H%M%S).txt"

# ── 1. stop everything (monitor first, so it writes its summary) ──────────
pkill -INT -f separation_monitor.py 2>/dev/null; sleep 3
for p in 'gz sim' gz-sim ros_gz_bridge Drone_Controller.py mission_orchestrator \
         perception_node.py bloom_world.py 'dashboard/app.py'; do
  pkill -9 -f "$p" 2>/dev/null
done
source /opt/ros/jazzy/setup.bash 2>/dev/null && ros2 daemon stop 2>/dev/null

# ── 2. stats ──────────────────────────────────────────────────────────────
{
cd "$S17" || exit 1
echo "################ RUN STATS  $(date) ################"

echo; echo "=== 1. mission summary (orchestrator)"
f=$(ls -t "$OUT16"/mission_stage16_*.txt 2>/dev/null | head -1)
[ -n "$f" ] && { echo "$f"; cat "$f"; } || echo "(none - the mission did not reach MISSION COMPLETE)"

echo; echo "=== 2. run summary (summarize_stage16_run.py)"
python3 summarize_stage16_run.py 2>&1 | tail -n 40

echo; echo "=== 3. separation summary"
f=$(ls -t "$OUT17"/separation_summary_*.txt 2>/dev/null | head -1)
[ -n "$f" ] && { echo "$f"; cat "$f"; } || echo "(none - was separation_monitor.py running?)"

echo; echo "=== 4. close approaches by phase"
python3 violations_report.py 2>&1 | tail -n 40

echo; echo "=== 5. duplicates / re-pollination check"
python3 - <<'PYEOF'
import csv, glob, math, os
fs = glob.glob(os.path.expanduser('~/Desktop/FYP/mission_outputs/stage1[67]/pollination_stage16_*.csv'))
if not fs:
    print('(no pollination CSV found)')
else:
    f = max(fs, key=os.path.getmtime)
    rows = list(csv.DictReader(open(f)))
    pts = [(float(r['x']), float(r['y'])) for r in rows]
    parent = list(range(len(pts)))
    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]; i = parent[i]
        return i
    close = 0
    for i in range(len(pts)):
        for j in range(i):
            if math.dist(pts[i], pts[j]) < 0.5:
                close += 1; parent[find(i)] = find(j)
    per_drone = {}
    for r in rows: per_drone[r['drone_id']] = per_drone.get(r['drone_id'], 0) + 1
    print(os.path.basename(f))
    print('pollination events           :', len(rows))
    print('event pairs closer than 0.5 m:', close, ' (0 = no flower visited twice)')
    print('distinct physical flowers    :', len({find(i) for i in range(len(pts))}))
    print('events per drone             :', dict(sorted(per_drone.items())))
PYEOF

echo; echo "=== 6. field size for reference"
python3 - <<'PYEOF'
import json
try:
    d = json.load(open('/tmp/stage16_flowers.json'))
    print('flowers in the field (registry):', len(d.get('flowers', [])))
except Exception as e:
    print('registry not readable:', e)
PYEOF

echo; echo "=== 7. anything still running?"
ps aux | grep -E "gz sim|Drone_Controller|perception_node|mission_orchestrator|bloom_world|separation_monitor" | grep -v grep || echo "nothing - all stopped"
} 2>&1 | tee "$REPORT"
echo; echo "Saved to: $REPORT"
