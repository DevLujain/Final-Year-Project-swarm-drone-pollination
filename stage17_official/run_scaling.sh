#!/usr/bin/env bash
# run_scaling.sh - objective O3: the same mission with 2, 4 and 6 drones, on several seeds.
#
#   bash run_scaling.sh                     # N = 2 4 6, seeds 43 44 45, run H (about 5-7 h)
#   NS="2 4" SEEDS="43" bash run_scaling.sh # a smaller set
#   RUN=H_safety_filter is the default; any run name from run_batch.sh works.
#   Runs in Docker by default (LAUNCH=./launch_stage16.sh to use the PC launcher instead).
#
# For each N and seed it sets swarm.n_drones and bloom_seed in stage16_config.yaml,
# runs run_batch.sh, and at the end puts the config back exactly as it was.
# Results go to batch_summary.txt as usual; then:  python3 run_report.py  -> scaling.csv
set +u
S17="${S17:-$HOME/Desktop/FYP/stage17}"
NS="${NS:-2 4 6}"
SEEDS="${SEEDS:-43 44 45}"
RUN="${RUN:-H_safety_filter}"
cd "$S17" || { echo "cannot cd to $S17"; exit 1; }
CFG=stage16_config.yaml
BACKUP="$CFG.before_scaling_$(date +%Y%m%d_%H%M)"
cp "$CFG" "$BACKUP"
restore() { cp "$BACKUP" "$CFG"; echo "config restored from $BACKUP"; }
trap restore EXIT

export PYTHONNOUSERSITE=1
for n in $NS; do
  for seed in $SEEDS; do
    sed -i -E "0,/^(\s*n_drones:\s*)[0-9]+/s//\1$n/" "$CFG"
    sed -i -E "0,/^(\s*bloom_seed:\s*)-?[0-9]+/s//\1$seed/" "$CFG"
    got_n=$(grep -E '^\s*n_drones:' "$CFG" | head -1 | sed -E 's/.*n_drones:\s*([0-9]+).*/\1/')
    got_s=$(grep -E '^\s*bloom_seed:' "$CFG" | head -1 | sed -E 's/.*bloom_seed:\s*(-?[0-9]+).*/\1/')
    if [ "$got_n" != "$n" ] || [ "$got_s" != "$seed" ]; then
      echo "STOP: could not set n_drones=$n bloom_seed=$seed in $CFG"; exit 1
    fi
    echo; echo "################ N=$n  seed=$seed  run=$RUN  $(date +%H:%M)"
    # fewer drones take longer: allow up to 100 min per run
    LAUNCH="${LAUNCH:-./docker_launch.sh}" NDRONES=$n TIMEOUT_S="${TIMEOUT_S:-6000}" bash run_batch.sh "$RUN"
  done
done
echo; echo "scaling finished $(date). Next:  python3 run_report.py"
