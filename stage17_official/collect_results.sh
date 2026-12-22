#!/usr/bin/env bash
# Gathers every result file into ONE zip to upload to Claude (or keep as a backup).
# Usage: bash collect_results.sh      -> ~/Desktop/FYP/results_<date>.zip
F=~/Desktop/FYP
D=$(mktemp -d)/results_$(date +%Y%m%d)
mkdir -p "$D"/{scaling,ai,screenshots}
cp $F/mission_outputs/stage17/{batch_summary.txt,run_table.csv,run_table.md,scaling.csv,closest_approach.png,mission_time.png} "$D/scaling/" 2>/dev/null
cp $F/mission_outputs/stage16/{phase_breakdown.csv,phase_chart.png} "$D/scaling/" 2>/dev/null
cp $F/retrain/result.txt "$D/ai/detector_retrain_result.txt" 2>/dev/null
cp $F/readiness/result.txt "$D/ai/bloom_check_result.txt" 2>/dev/null
cp $F/videos/mission/ql6y2NlJwUg/{summary.txt,audit_1.jpg,audit_2.jpg,audit_3.jpg} "$D/ai/" 2>/dev/null
# screenshots taken in the last 3 days
find ~/Pictures -iname "*.png" -mtime -3 -exec cp {} "$D/screenshots/" \; 2>/dev/null
(cd "$(dirname "$D")" && python3 -m zipfile -c "$F/results_$(date +%Y%m%d).zip" "$(basename "$D")")
ls -lh "$F/results_$(date +%Y%m%d).zip"
find "$D" -type f | sed "s#$D/##" | sort
