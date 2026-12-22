#!/usr/bin/env bash
# Converts every recorded MP4 (mp4v) to H.264 so it plays in Google Drive / browsers.
# Skips files that already have an _h264 copy.   Usage: bash convert_videos.sh
V=~/Desktop/FYP/videos
n=0
for f in $(find "$V/compare" "$V/pollination" "$V/mission" "$V/swarm" -name "*.mp4" ! -name "*_h264.mp4" 2>/dev/null); do
  out="${f%.mp4}_h264.mp4"
  [ -f "$out" ] && continue
  ffmpeg -v error -y -i "$f" -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p "$out" && n=$((n+1)) && echo "  $out"
done
echo "converted $n video(s)"
