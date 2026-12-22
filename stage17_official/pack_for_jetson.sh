#!/usr/bin/env bash
# Run on YOUR PC: builds ~/Desktop/FYP/jetson_package.zip to send to the colleague.
set -e
FYP=~/Desktop/FYP
P=$FYP/jetson_package
VIDEO=${1:-$FYP/videos/input/ql6y2NlJwUg.mp4}
rm -rf "$P" "$FYP/jetson_package.zip"
mkdir -p "$P/stage17" "$P/ros2_ws" "$P/videos/input"
cp "$FYP/stage17/video_analyze.py" "$FYP/stage17/video_mission.py" "$P/stage17/"
cp "$FYP/stage17/run_on_jetson.sh" "$FYP/stage17/README_JETSON.md" "$P/"
cp "$FYP/ros2_ws/sunflower_video_best.pt" "$FYP/ros2_ws/readiness_best.pt" "$P/ros2_ws/"
cp "$VIDEO" "$P/videos/input/"
cd "$FYP" && python3 -m zipfile -c jetson_package.zip jetson_package
ls -lh "$FYP/jetson_package.zip"
