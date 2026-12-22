#!/usr/bin/env bash
# docker_launch.sh - start one Stage 17 mission inside the Docker image.
# Drop-in for launch_stage16.sh in run_batch.sh:
#   LAUNCH=./docker_launch.sh bash run_batch.sh D_gate
# or on its own:
#   bash docker_launch.sh
#
# The container shares the PC's network and /tmp, and mounts ~/Desktop/FYP at
# the same path, so run_batch.sh, the separation monitor (on the PC), the
# dashboard (http://127.0.0.1:5000) and all output folders work unchanged.
# Optional limits for the whole simulation, e.g.  CPUS=8 MEM=12g bash docker_launch.sh
set -e
HERE="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
FYP="$HOME/Desktop/FYP"
IMAGE="${IMAGE:-stage17:jazzy}"
NAME="${NAME:-stage17_sim}"

docker rm -f "$NAME" >/dev/null 2>&1 || true
LIMITS=""
[ -n "$CPUS" ] && LIMITS+=" --cpus=$CPUS"
[ -n "$MEM" ]  && LIMITS+=" --memory=$MEM"

docker run -d --rm --name "$NAME" \
  --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
  --network host --ipc host \
  --user "$(id -u):$(id -g)" \
  --tmpfs "$HOME:rw,exec,mode=1777" \
  -e HOME="$HOME" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e LAYER_DZ="${LAYER_DZ:-1.0}" -e VFIRST="${VFIRST:-1.5}" \
  -e PARTITION_MODE="${PARTITION_MODE:-compact}" \
  -e WAIT=1 \
  -v "$FYP:$FYP" \
  -v /tmp:/tmp \
  -v /etc/localtime:/etc/localtime:ro \
  -w "$HERE" \
  $LIMITS \
  "$IMAGE" bash "$HERE/launch_headless.sh"

echo "container $NAME started. Follow it with:  docker logs -f $NAME"
echo "stop it with:  docker rm -f $NAME"
