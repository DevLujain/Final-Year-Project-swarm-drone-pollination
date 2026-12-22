#!/usr/bin/env bash
# meeting18.sh - Tue 17 Nov: safety re-measure for the Wed 18 Nov meeting.
# Runs A, B, C on seed 43 with the separation monitor at 25 Hz (about 75-90 min),
# keeping the seed 42 results safe, then prints the comparison table.
#
#   cd ~/Desktop/FYP/stage17 && bash meeting18.sh
#   (add  SEED=42  in front to re-run seed 42 at 25 Hz instead:  SEED=42 bash meeting18.sh)
set +u
S17="${S17:-$HOME/Desktop/FYP/stage17}"
OUT17="${OUT17:-$HOME/Desktop/FYP/mission_outputs/stage17}"
SEED="${SEED:-43}"
cd "$S17" || { echo "cannot cd to $S17"; exit 1; }
mkdir -p "$OUT17"

# 1. keep earlier results: move current run files into a folder named after their seed
OLD=$(grep -E '^\s*bloom_seed:' stage16_config.yaml | head -1 | sed -E 's/.*bloom_seed:\s*([-0-9]+).*/\1/')
if ls "$OUT17"/A_baseline.txt >/dev/null 2>&1; then
  KEEP="$OUT17/seed${OLD}_$(date +%Y%m%d_%H%M)"
  mkdir -p "$KEEP"
  mv "$OUT17"/A_baseline.txt "$OUT17"/B_layers.txt "$OUT17"/C_layers_vfirst.txt \
     "$OUT17"/batch_summary.txt "$OUT17"/monitor_*.log "$KEEP"/ 2>/dev/null
  echo "[1] earlier results saved in $KEEP"
else
  echo "[1] no earlier A_baseline.txt found - nothing to save"
fi

# 2. set the seed and the drone count (config backed up first)
cp stage16_config.yaml "stage16_config.yaml.bak_$(date +%Y%m%d_%H%M)"
sed -i -E "s/^(\s*bloom_seed:\s*)[-0-9]+/\1${SEED}/" stage16_config.yaml
sed -i -E "s/^(\s*n_drones:\s*)[0-9]+/\16/" stage16_config.yaml
grep -E '^\s*(bloom_seed|n_drones):' stage16_config.yaml
echo "[2] seed=$SEED  n_drones=6"

# 3. run A, B, C (monitor at 25 Hz is built into run_batch.sh); keep the PC awake
export PYTHONNOUSERSITE=1
systemd-inhibit --what=sleep:idle bash run_batch.sh

# 4. comparison table
python3 compare_seeds.py "$OUT17" "$SEED"
echo
echo "Next: bash finish_run.sh is already run per run. Check section 5 of $OUT17/C_layers_vfirst.txt (duplicates)."
