#!/usr/bin/env bash
# launch_headless.sh - Stage 17 launcher without terminal tabs or Gazebo window.
# Same nodes and the same parameters as launch_stage16.sh, but every process
# runs in the background with its own log file, and Gazebo runs as a server
# with off-screen (GPU) rendering for the cameras and ToF sensors.
#
# Works on the PC directly and inside the Docker container.
#   bash launch_headless.sh                 # start and return (like launch_stage16.sh)
#   WAIT=1 bash launch_headless.sh          # start and stay running (used by Docker)
#   LAYER_DZ, VFIRST, PARTITION_MODE are read from the environment as before.
#   To watch the 3D view: in another terminal, GZ_IP=127.0.0.1 gz sim -g
set -e

HERE="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
CONFIG="${1:-$HERE/stage16_config.yaml}"
[[ -f "$CONFIG" ]] || { echo "ERROR: config not found: $CONFIG"; exit 1; }

echo "────────────────────────────────────────────────────────"
echo "  Stage 17 headless launcher"
echo "  config: $CONFIG"
echo "────────────────────────────────────────────────────────"

read_yaml() {
python3 - "$1" "$2" << 'PYEOF'
import sys, yaml
with open(sys.argv[1]) as f: cfg = yaml.safe_load(f)
path = sys.argv[2].split('.')
v = cfg
for p in path: v = v[p]
if isinstance(v, list): print(' '.join(str(x) for x in v))
elif isinstance(v, bool): print('true' if v else 'false')
else: print(v)
PYEOF
}

N_DRONES=$(read_yaml "$CONFIG" 'swarm.n_drones')
MODE=$(read_yaml "$CONFIG" 'mode.type')
CURRENT_DAY=$(read_yaml "$CONFIG" 'mode.current_day')
DAY_MAX=$(read_yaml "$CONFIG" 'mission.bloom_window_days')
CRUISE_SPEED=$(read_yaml "$CONFIG" 'drone.cruise_speed_m_s')
APPROACH_SPEED=$(read_yaml "$CONFIG" 'drone.approach_speed_m_s')
CONTACT_SPEED=$(read_yaml "$CONFIG" 'drone.contact_descent_speed_m_s')
PISTIL_LEN=$(read_yaml "$CONFIG" 'drone.pistil_length_m')
TOF_C=$(read_yaml "$CONFIG" 'drone.tof_contact_distance_m')
BRUSH_DUR=$(read_yaml "$CONFIG" 'drone.brush_sweep_duration_s')
BATT_MIN=$(read_yaml "$CONFIG" 'drone.battery_full_minutes')
BATT_SWAP=$(read_yaml "$CONFIG" 'drone.battery_swap_seconds')
CRUISE_Z=$(read_yaml "$CONFIG" 'mission_altitudes.cruise_m')
APPROACH_Z=$(read_yaml "$CONFIG" 'mission_altitudes.approach_m')
SURVEY_Z=$(read_yaml "$CONFIG" 'mission_altitudes.survey_m')
FIELD_X=$(read_yaml "$CONFIG" 'mission.field_size_m' | awk '{print $1}')
FIELD_Y=$(read_yaml "$CONFIG" 'mission.field_size_m' | awk '{print $2}')
P_HFOV=$(read_yaml "$CONFIG" 'perception.hfov_deg')
P_W=$(read_yaml "$CONFIG" 'perception.image_width')
P_H=$(read_yaml "$CONFIG" 'perception.image_height')
P_DEDUP=$(read_yaml "$CONFIG" 'perception.dedup_radius_m')
P_AREA_MIN=$(read_yaml "$CONFIG" 'perception.min_blob_area_px')
P_AREA_MAX=$(read_yaml "$CONFIG" 'perception.max_blob_area_px')
P_H_MIN=$(read_yaml "$CONFIG" 'perception.hsv_h_min')
P_H_MAX=$(read_yaml "$CONFIG" 'perception.hsv_h_max')
P_S_MIN=$(read_yaml "$CONFIG" 'perception.hsv_s_min')
P_V_MIN=$(read_yaml "$CONFIG" 'perception.hsv_v_min')
P_SX=$(read_yaml "$CONFIG" 'perception.image_to_world_x_sign')
P_SY=$(read_yaml "$CONFIG" 'perception.image_to_world_y_sign')
P_SWAP=$(read_yaml "$CONFIG" 'perception.image_swap_xy')
P_MIN_ALT=$(read_yaml "$CONFIG" 'perception.min_altitude_for_detect_m')
P_MIN_BROWN=$(read_yaml "$CONFIG" 'perception.min_brown_samples')
P_BH_MIN=$(read_yaml "$CONFIG" 'perception.hsv_brown_h_min')
P_BH_MAX=$(read_yaml "$CONFIG" 'perception.hsv_brown_h_max')
P_BS_MIN=$(read_yaml "$CONFIG" 'perception.hsv_brown_s_min')
P_BV_MIN=$(read_yaml "$CONFIG" 'perception.hsv_brown_v_min')
P_BV_MAX=$(read_yaml "$CONFIG" 'perception.hsv_brown_v_max')
P_GH_MIN=$(read_yaml "$CONFIG" 'perception.hsv_green_h_min')
P_GH_MAX=$(read_yaml "$CONFIG" 'perception.hsv_green_h_max')
P_GS_MIN=$(read_yaml "$CONFIG" 'perception.hsv_green_s_min')
P_GV_MIN=$(read_yaml "$CONFIG" 'perception.hsv_green_v_min')
DASH_ENABLED=$(read_yaml "$CONFIG" 'dashboard.enabled')
DASH_PORT=$(read_yaml "$CONFIG" 'dashboard.port')
DASH_HOST=$(read_yaml "$CONFIG" 'dashboard.host')
LOG_DIR=$(read_yaml "$CONFIG" 'logging.log_directory')

echo "  n_drones=$N_DRONES  mode=$MODE  day=$CURRENT_DAY..$DAY_MAX"
echo "  field ${FIELD_X}x${FIELD_Y} m"

# per-process logs (replaces the terminal tabs)
PROC_LOGS="${PROC_LOGS:-$HOME/Desktop/FYP/mission_outputs/stage17/proc_logs}"
mkdir -p "$PROC_LOGS"
echo "  process logs: $PROC_LOGS"

ROS_SETUP="/opt/ros/jazzy/setup.bash"
PRE="source $ROS_SETUP; ${FYP_OVERLAY:+source $FYP_OVERLAY;} export GZ_IP=127.0.0.1;"
run_bg() {   # run_bg NAME "COMMAND"
  local name="$1"; shift
  nohup bash -c "$PRE $*" > "$PROC_LOGS/$name.log" 2>&1 &
  echo "   started $name (pid $!)"
}

echo ""
echo "── Generating field & SDF…"
python3 "$HERE/Field_generator.py" --config "$CONFIG"

declare -a BASE_X BASE_Y
mapfile -t SPEC_LINES < <(python3 - "$HERE/drone_specs.json" << 'PYEOF'
import json, sys
with open(sys.argv[1]) as f: specs = json.load(f)
for s in specs: print(f"{s['drone_id']} {s['base_x']} {s['base_y']}")
PYEOF
)
for line in "${SPEC_LINES[@]}"; do
  read -r did bx by <<< "$line"
  BASE_X[$did]=$bx; BASE_Y[$did]=$by
done

echo ""
echo "── Killing leftover processes…"
for p in 'gz sim' gz-sim ros_gz_bridge Drone_Controller.py mission_orchestrator \
         perception_node.py bloom_world.py 'dashboard/app.py'; do
  pkill -9 -f "$p" 2>/dev/null || true
done
( source "$ROS_SETUP"; ros2 daemon stop ) >/dev/null 2>&1 || true
sleep 2

WORLD="/tmp/stage16_world.sdf"
echo ""
echo "── Starting Gazebo server (headless rendering)…"
run_bg gazebo "gz sim -v 2 -s -r --headless-rendering $WORLD"
sleep 10

BRIDGE_ARGS=""
for i in $(seq 0 $((N_DRONES - 1))); do
  BRIDGE_ARGS+=" /model/drone_${i}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist"
  BRIDGE_ARGS+=" /model/drone_${i}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose"
  BRIDGE_ARGS+=" /world/stage16_world/model/drone_${i}/link/base_link/sensor/camera/image@sensor_msgs/msg/Image[gz.msgs.Image"
  BRIDGE_ARGS+=" /world/stage16_world/model/drone_${i}/link/base_link/sensor/tof_brush/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"
done
REMAPS=""
for i in $(seq 0 $((N_DRONES - 1))); do
  REMAPS+=" -r /world/stage16_world/model/drone_${i}/link/base_link/sensor/camera/image:=/drone_${i}/camera/image_raw"
  REMAPS+=" -r /world/stage16_world/model/drone_${i}/link/base_link/sensor/tof_brush/scan:=/drone_${i}/tof_brush/scan"
done

echo "── Starting ros_gz_bridge…"
run_bg gz_bridge "ros2 run ros_gz_bridge parameter_bridge $BRIDGE_ARGS --ros-args $REMAPS"
sleep 5

echo "── Starting orchestrator…"
run_bg orch "python3 $HERE/mission_orchestrator.py --ros-args \
     -p partition_mode:=${PARTITION_MODE:-compact} \
     -p n_drones:=$N_DRONES \
     -p mode:='$MODE' \
     -p current_day:=$CURRENT_DAY \
     -p bloom_window_days:=$DAY_MAX \
     -p flowers_json:='/tmp/stage16_flowers.json' \
     -p log_directory:='$LOG_DIR' \
     -p dedup_radius_m:=$P_DEDUP \
     -p init_dwell_s:=6.0 \
     -p merge_dwell_s:=2.0 \
     -p day_settle_s:=3.0"

echo "── Starting bloom_world…"
sleep 1
run_bg bloom "python3 $HERE/bloom_world.py --ros-args \
     -p world_name:='stage16_world' \
     -p current_day:=$CURRENT_DAY \
     -p flowers_json:='/tmp/stage16_flowers.json'"

sleep 3
for i in $(seq 0 $((N_DRONES - 1))); do
  bx=${BASE_X[$i]}; by=${BASE_Y[$i]}
  echo "── Starting controller for drone $i (base=$bx,$by)…"
  run_bg "ctrl_$i" "python3 $HERE/Drone_Controller.py --ros-args \
       -p layer_dz_m:=$(LC_ALL=C printf %.2f "${LAYER_DZ:-1.0}") \
       -p vertical_first_radius_m:=$(LC_ALL=C printf %.2f "${VFIRST:-1.5}") \
       -p drone_id:=$i \
       -p n_drones:=$N_DRONES \
       -p base_x:=$bx \
       -p base_y:=$by \
       -p field_size_x:=$FIELD_X \
       -p field_size_y:=$FIELD_Y \
       -p survey_altitude_m:=$SURVEY_Z \
       -p cruise_altitude_m:=$CRUISE_Z \
       -p approach_altitude_m:=$APPROACH_Z \
       -p cruise_speed_m_s:=$CRUISE_SPEED \
       -p approach_speed_m_s:=$APPROACH_SPEED \
       -p contact_descent_speed_m_s:=$CONTACT_SPEED \
       -p pistil_length_m:=$PISTIL_LEN \
       -p tof_contact_m:=$TOF_C \
       -p brush_sweep_duration_s:=$BRUSH_DUR \
       -p battery_full_minutes:=$BATT_MIN \
       -p battery_swap_duration_s:=$BATT_SWAP"
  sleep 0.4
done

echo ""
for i in $(seq 0 $((N_DRONES - 1))); do
  echo "── Starting perception_node for drone $i…"
  run_bg "perc_$i" "PYTHONNOUSERSITE=1 python3 $HERE/perception_node.py --ros-args \
       -p drone_id:=$i \
       -p world_name:='stage16_world' \
       -p camera_hfov_deg:=$P_HFOV \
       -p camera_width:=$P_W \
       -p camera_height:=$P_H \
       -p dedup_radius_m:=$P_DEDUP \
       -p min_blob_area_px:=$P_AREA_MIN \
       -p max_blob_area_px:=$P_AREA_MAX \
       -p hsv_h_min:=$P_H_MIN \
       -p hsv_h_max:=$P_H_MAX \
       -p hsv_s_min:=$P_S_MIN \
       -p hsv_v_min:=$P_V_MIN \
       -p image_to_world_x_sign:=$P_SX \
       -p image_to_world_y_sign:=$P_SY \
       -p image_swap_xy:=$P_SWAP \
       -p min_altitude_for_detect_m:=$P_MIN_ALT \
       -p min_brown_samples:=$P_MIN_BROWN \
       -p hsv_brown_h_min:=$P_BH_MIN \
       -p hsv_brown_h_max:=$P_BH_MAX \
       -p hsv_brown_s_min:=$P_BS_MIN \
       -p hsv_brown_v_min:=$P_BV_MIN \
       -p hsv_brown_v_max:=$P_BV_MAX \
       -p hsv_green_h_min:=$P_GH_MIN \
       -p hsv_green_h_max:=$P_GH_MAX \
       -p hsv_green_s_min:=$P_GS_MIN \
       -p hsv_green_v_min:=$P_GV_MIN \
       -p field_size_x_m:=$FIELD_X \
       -p field_size_y_m:=$FIELD_Y"
  sleep 0.4
done

if [[ "$DASH_ENABLED" == "true" || "$DASH_ENABLED" == "True" ]]; then
  echo ""
  echo "── Starting dashboard on http://${DASH_HOST}:${DASH_PORT} …"
  run_bg dashboard "export STAGE16_N_DRONES=$N_DRONES; \
     export STAGE16_FIELD_X=$FIELD_X; \
     export STAGE16_FIELD_Y=$FIELD_Y; \
     export STAGE16_DASH_PORT=$DASH_PORT; \
     export STAGE16_DASH_HOST='$DASH_HOST'; \
     python3 $HERE/dashboard/app.py"
fi

echo ""
echo "════════════════════════════════════════════════════════"
echo "  Stage 17 launched (headless)."
echo "  Dashboard: http://${DASH_HOST}:${DASH_PORT}"
echo "  Logs: $LOG_DIR   Process logs: $PROC_LOGS"
echo "════════════════════════════════════════════════════════"

if [ "${WAIT:-0}" = "1" ]; then
  wait
fi
