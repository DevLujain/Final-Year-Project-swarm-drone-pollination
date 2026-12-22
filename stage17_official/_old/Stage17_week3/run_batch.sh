#!/usr/bin/env bash
# run_batch.sh - run several Stage 17 missions back to back, unattended.
#
#   bash run_batch.sh                      # runs A, B, C and D (about 2 h)
#   bash run_batch.sh H_safety_filter      # run only the ones you name
#   (E_gate_yield and F_yield_v3 use the same settings; F is the name for runs
#    with the week 3c controller, so its results are not mixed up with E's)
#
# D_gate = layers + climb-out + height-change gate (week 3). The gate radius
# reaches the controllers through /tmp/stage17_height_gate.
#
# Per run it: cleans up, starts the separation monitor, launches the mission,
# waits until the orchestrator writes its mission summary, stops everything,
# saves the stats as  mission_outputs/stage17/<run name>.txt  and adds the key
# numbers to  mission_outputs/stage17/batch_summary.txt
#
# Needs a desktop session (the launcher opens terminal tabs). To stop the PC
# from sleeping during the batch, start it with:
#   systemd-inhibit --what=sleep:idle bash run_batch.sh
set +u
S17="${S17:-$HOME/Desktop/FYP/stage17}"
OUT16="${OUT16:-$HOME/Desktop/FYP/mission_outputs/stage16}"
OUT17="${OUT17:-$HOME/Desktop/FYP/mission_outputs/stage17}"
LAUNCH="${LAUNCH:-./launch_stage16.sh}"
NDRONES="${NDRONES:-6}"
TIMEOUT_S="${TIMEOUT_S:-3000}"          # give up on a run after 50 min
ALL_CONFIGS=("A_baseline 0.0 0.0 0.0 0 2 0" "B_layers 1.0 0.0 0.0 0 2 0" "C_layers_vfirst 1.0 1.5 0.0 0 2 0" "D_gate 1.0 1.5 2.0 0 2 0" "E_gate_yield 1.0 1.5 2.0 1 2 0" "F_yield_v3 1.0 1.5 2.0 1 2 0" "G_3layers 0.8 1.5 2.0 1 3 0" "H_safety_filter 1.0 1.5 0.0 0 2 0.80/1.60")   # name LAYER_DZ VFIRST GATE_RADIUS CRUISE_YIELD N_LAYERS SAFETY_FILTER(Rh/Rv)

cd "$S17" || { echo "cannot cd to $S17"; exit 1; }
mkdir -p "$OUT17"

if grep -qE '^\s*bloom_seed:\s*-1' stage16_config.yaml; then
  echo "STOP: bloom_seed is -1 (random). Set it to a fixed number, e.g. 42, so the runs are comparable."
  exit 1
fi
SEED=$(grep -E '^\s*bloom_seed:' stage16_config.yaml | head -1 | sed -E 's/.*bloom_seed:\s*([-0-9]+).*/\1/')
N_CFG=$(grep -E '^\s*n_drones:' stage16_config.yaml | head -1 | sed -E 's/.*n_drones:\s*([0-9]+).*/\1/')
if [ "$N_CFG" != "$NDRONES" ]; then
  echo "STOP: stage16_config.yaml says n_drones: $N_CFG but this batch expects $NDRONES."
  exit 1
fi

SELECTED=()
for c in "${ALL_CONFIGS[@]}"; do
  name="${c%% *}"
  if [ $# -eq 0 ]; then SELECTED+=("$c"); continue; fi
  for want in "$@"; do [ "$want" = "$name" ] && SELECTED+=("$c"); done
done
[ ${#SELECTED[@]} -eq 0 ] && { echo "no matching run names. Choices: A_baseline B_layers C_layers_vfirst D_gate E_gate_yield F_yield_v3 G_3layers H_safety_filter"; exit 1; }

stop_all() {
  pkill -INT -f separation_monitor.py 2>/dev/null; sleep 3
  for p in 'gz sim' gz-sim ros_gz_bridge Drone_Controller.py mission_orchestrator \
           perception_node.py bloom_world.py 'dashboard/app.py'; do
    pkill -9 -f "$p" 2>/dev/null
  done
  docker rm -f stage17_sim >/dev/null 2>&1
}

SUMMARY="$OUT17/batch_summary.txt"
echo "batch started $(date)   seed=$SEED   drones=$NDRONES" | tee -a "$SUMMARY"

for c in "${SELECTED[@]}"; do
  read -r name dz vf gr cy nl cbf <<< "$c"
  echo; echo "=== $(date +%H:%M:%S)  starting run $name  (LAYER_DZ=$dz VFIRST=$vf GATE=$gr YIELD=$cy LAYERS=$nl FILTER=$cbf)"
  stop_all; sleep 2
  echo "$gr" > /tmp/stage17_height_gate
  echo "$cy" > /tmp/stage17_cruise_yield
  echo "$nl" > /tmp/stage17_layers
  echo "${cbf/\// }" > /tmp/stage17_cbf
  rm -f /tmp/stage17_gate_drone_*.json
  source /opt/ros/jazzy/setup.bash 2>/dev/null
  export GZ_IP=127.0.0.1
  nohup python3 separation_monitor.py --ros-args -p n_drones:="$NDRONES" -p rate_hz:=25.0 > "$OUT17/monitor_$name.log" 2>&1 &
  sleep 5
  marker="$OUT17/.marker_$name"; touch "$marker"
  LAYER_DZ="$dz" VFIRST="$vf" $LAUNCH > "$OUT17/launch_$name.log" 2>&1

  t0=$(date +%s); status="finished"
  while true; do
    newest=$(ls -t "$OUT16"/mission_stage16_*.txt 2>/dev/null | head -1)
    if [ -n "$newest" ] && [ "$newest" -nt "$marker" ]; then break; fi
    el=$(( $(date +%s) - t0 ))
    if [ "$el" -gt "$TIMEOUT_S" ]; then status="TIMED OUT"; break; fi
    # stall watchdog: no pollination for 12 min (15 min at the start) = stuck
    pf=$(ls -t "$OUT16"/pollination_stage16_*.csv 2>/dev/null | head -1)
    if [ -n "$pf" ] && [ "$pf" -nt "$marker" ]; then idle=$(( $(date +%s) - $(stat -c %Y "$pf") )); lim=720
    else idle=$el; lim=900; fi
    if [ "$idle" -gt "$lim" ]; then status="STALLED (no pollination for $((idle/60)) min)"; break; fi
    sleep 10
  done
  echo "    run $name: $status after $(( $(date +%s) - t0 )) s"
  sleep 5
  bash "$S17/finish_run.sh" > "$OUT17/finish_$name.log" 2>&1
  latest=$(ls -t "$OUT17"/run_stats_*.txt 2>/dev/null | head -1)
  if [ -n "$latest" ] && [ "$latest" -nt "$marker" ]; then
    mv "$latest" "$OUT17/$name.txt"
  else
    echo "    WARNING: finish_run.sh made no new report for $name (see finish_$name.log)"
    echo "WARNING: no new report for $name - nothing was saved" > "$OUT17/$name.txt"
  fi
  {
    echo "--- $name  (LAYER_DZ=$dz VFIRST=$vf GATE=$gr YIELD=$cy LAYERS=$nl FILTER=$cbf)  $status"
    [ "$status" != "finished" ] && echo "   NOTE: run did not finish - pollinated/duration/landmarks below come from an OLDER mission file; ignore them"
    python3 - <<'PYEOF' 2>/dev/null
import glob, json
d = [json.load(open(f)) for f in sorted(glob.glob('/tmp/stage17_gate_drone_*.json'))]
if d:
    print('   height gate: radius %s m on %d drones, holds=%d, total wait=%.0f s, timeouts=%d' % (
        '/'.join(sorted({str(x['radius_m']) for x in d})), len(d),
        sum(x['holds'] for x in d), sum(x['wait_s'] for x in d), sum(x['timeouts'] for x in d)))
    if d and 'cruise_z' in d[0]:
        print('   cruise heights by drone: ' + '  '.join('D%d=%.1f' % (x['drone'], x['cruise_z']) for x in d))
    if any(x.get('cbf_on') for x in d):
        mh = [x['cbf_min_h'] for x in d if x.get('cbf_min_h') is not None]
        print('   safety filter: Rh=%s m Rv=%s m, avoiding for %.0f s (all drones), lowest h=%s, boxed-in events=%d' % (
            d[0]['cbf_rh'], d[0]['cbf_rv'], sum(x.get('cbf_active_s', 0) for x in d),
            ('%.2f' % min(mh)) if mh else '-', sum(x.get('cbf_infeasible', 0) for x in d)))
    if any(x.get('yield_on') for x in d):
        print('   cruise yield: on, yields=%d, total wait=%.0f s, timeouts=%d' % (
            sum(x.get('yields', 0) for x in d), sum(x.get('yield_s', 0) for x in d),
            sum(x.get('yield_timeouts', 0) for x in d)))
else:
    print('   height gate: no stats files (old controller?)')
PYEOF
    grep -E "pollinated:|duration:|landmarks:|overall minimum|violation episodes|distinct physical|event pairs" "$OUT17/$name.txt" 2>/dev/null | sed 's/^ */   /'
  } | tee -a "$SUMMARY"
done

stop_all
rm -f /tmp/stage17_height_gate /tmp/stage17_cruise_yield /tmp/stage17_layers /tmp/stage17_cbf
echo; echo "batch finished $(date). Summary: $SUMMARY"
