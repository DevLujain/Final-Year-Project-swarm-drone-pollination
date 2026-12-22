#!/usr/bin/env bash
# Stage 17 AI video mission on an NVIDIA Jetson, inside Docker (free images).
# Picks the right Ultralytics image for the Jetson's JetPack version.
#
#   bash run_on_jetson.sh            # GPU run
#   bash run_on_jetson.sh --cpu      # CPU-only run (for comparison)
#   bash run_on_jetson.sh --imgsz 960 --show-per-drone 2   # extra options pass through
#
# Results: videos/mission/<video>_<gpu|cpu>_<time>/  (summary.txt has the AI SPEED line)
set -e
cd "$(dirname "$0")"
PKG=$(pwd)

MODE=gpu
if [ "$1" = "--cpu" ]; then MODE=cpu; shift; fi

# 1. JetPack version -> Docker image (Ultralytics publishes one per JetPack)
REL=$(head -1 /etc/nv_tegra_release 2>/dev/null | sed -E 's/^# R([0-9]+).*/\1/')
case "$REL" in
  32) TAG=latest-jetson-jetpack4; IMGSZ=640  ;;   # Jetson Nano B01 (JetPack 4.6)
  35) TAG=latest-jetson-jetpack5; IMGSZ=960  ;;   # Xavier / Orin on JetPack 5
  36) TAG=latest-jetson-jetpack6; IMGSZ=1280 ;;   # Orin Nano (Super) on JetPack 6
  *)  if [ -n "$REL" ] && [ "$REL" -ge 38 ] 2>/dev/null; then
        TAG=latest-nvidia-arm64; IMGSZ=1280       # JetPack 7 (Ubuntu 24.04)
      else
        echo "This is not a Jetson (no /etc/nv_tegra_release). Stop."; exit 1
      fi ;;
esac
IMAGE=ultralytics/ultralytics:$TAG
echo "Jetson L4T R$REL -> $IMAGE  (mode: $MODE, default imgsz $IMGSZ)"

# 2. the video to analyse (first .mp4 in videos/input)
VIDEO=$(ls videos/input/*.mp4 | head -1)
STEM=$(basename "$VIDEO" .mp4)
[ -f ros2_ws/sunflower_video_best.pt ] || { echo "missing ros2_ws/sunflower_video_best.pt"; exit 1; }

# 3. run
docker pull "$IMAGE"
if [ "$MODE" = gpu ]; then DEV="--runtime nvidia"; ENVV=""; else DEV=""; ENVV="-e CUDA_VISIBLE_DEVICES="; fi
docker run --rm --ipc=host $DEV $ENVV \
  -v "$PKG":/root/Desktop/FYP -w /root/Desktop/FYP/stage17 "$IMAGE" \
  bash -c "pip install -q lap >/dev/null 2>&1 || true
           python3 video_mission.py /root/Desktop/FYP/$VIDEO \
             --model /root/Desktop/FYP/ros2_ws/sunflower_video_best.pt \
             --max-seconds 11 --ready-rule open --imgsz $IMGSZ $*
           chown -R $(id -u):$(id -g) /root/Desktop/FYP/videos"

# 4. keep each run separate
OUT=videos/mission/${STEM}_${MODE}_$(date +%Y%m%d_%H%M)
mv "videos/mission/$STEM" "$OUT"
echo
cat "$OUT/summary.txt"
echo "results: $PKG/$OUT"
