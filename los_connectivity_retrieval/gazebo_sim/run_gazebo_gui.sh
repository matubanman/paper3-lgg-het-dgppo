#!/usr/bin/env bash
# Launch Gazebo 11 GUI (+ optional RViz) on isolated ROS/Gazebo ports (11641/11642)
# so existing background tasks on other ports are completely unaffected.
#
# Supported authentic room-based & dense forest/pillar scenes:
#   office | willowgarage_west | willowgarage_east | ward_clinic | turtlebot3_house | aws_hospital | robocup_indoor |
#   forest | forest_thin | barn_mid | ego_swarm_8
#
# Usage:
#   ./run_gazebo_gui.sh <scene> <use_rviz:true|false> <mode:refined|apf_los|legacy> [num_robots] [paused:true|false]
# Examples:
#   ./run_gazebo_gui.sh office true refined          # Default vehicle count of scene (8 for office)
#   ./run_gazebo_gui.sh office true refined 5        # Custom total vehicle count: 5 (1 Leader + 4 Followers)
#   ./run_gazebo_gui.sh office true apf_los 10       # APF-LOS with 10 vehicles (1 Leader + 9 Followers)
#   ./run_gazebo_gui.sh ward_clinic true refined true 6  # Paused on startup with 6 vehicles

set -eo pipefail
SCENE="${1:-office}"
USE_RVIZ="${2:-true}"
MODE="${3:-refined}"
ARG4="${4:-}"
ARG5="${5:-}"

PAUSED="false"
NUM_ROBOTS="${NUM_ROBOTS:-0}"

if [[ "${ARG4}" =~ ^[0-9]+$ ]]; then
  NUM_ROBOTS="${ARG4}"
  if [[ "${ARG5}" == "true" || "${ARG5}" == "false" ]]; then
    PAUSED="${ARG5}"
  fi
elif [[ "${ARG4}" == "true" || "${ARG4}" == "false" ]]; then
  PAUSED="${ARG4}"
  if [[ "${ARG5}" =~ ^[0-9]+$ ]]; then
    NUM_ROBOTS="${ARG5}"
  fi
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/noetic/setup.bash
source "${SCRIPT_DIR}/catkin_ws/devel/setup.bash"

# Clean up ONLY lingering processes bound to our dedicated GUI ports (11641 / 11642)
# so switching between maps rapidly after Ctrl+C never connects to a previous map's gzserver.
python3 - <<'PYCLEAN'
import os, signal, time
from pathlib import Path

target_pids = []
my_pid = os.getpid()
for proc_dir in Path("/proc").iterdir():
    if not proc_dir.name.isdigit():
        continue
    pid = int(proc_dir.name)
    if pid == my_pid:
        continue
    try:
        env_bytes = (proc_dir / "environ").read_bytes()
        cmd_bytes = (proc_dir / "cmdline").read_bytes()
    except Exception:
        continue
    if (
        b"11641" in env_bytes
        or b"11642" in env_bytes
        or b"11641" in cmd_bytes
        or b"11642" in cmd_bytes
    ):
        target_pids.append(pid)

for pid in target_pids:
    try:
        os.kill(pid, signal.SIGTERM)
    except Exception:
        pass
if target_pids:
    time.sleep(0.6)
    for pid in target_pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except Exception:
            pass
PYCLEAN

# Ensure generated room .world and .rviz files (matched to NUM_ROBOTS) are up to date before roslaunch
python3 -c "import sys; sys.path.insert(0, '${SCRIPT_DIR}'); from public_room_scenes import ensure_public_room_world_files, _write_scene_rviz_configs; ensure_public_room_world_files(); _write_scene_rviz_configs('${SCENE}', int('${NUM_ROBOTS}'))"

export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/hospital/models:/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/bookstore/bookstore/models:/home/c216/shiyan/src/worlds/gazebo_maps-master/exploration_complex:/home/c216/XTDrone/sitl_config/models:${GAZEBO_MODEL_PATH:-}"
export ROS_MASTER_URI="http://127.0.0.1:11641"
export GAZEBO_MASTER_URI="http://127.0.0.1:11642"
export GAZEBO_IP="127.0.0.1"
# Isolate Gazebo 11 ignition-transport UDP multicast (ports 10317/10318) from other background gzserver tasks!
export IGN_PARTITION="los_retrieval_11642"
export IGN_IP="127.0.0.1"
export DISPLAY="${DISPLAY:-:0}"

echo "Starting Gazebo 11 GUI + RViz=${USE_RVIZ} for scene '${SCENE}' (controller_mode=${MODE}, num_robots=${NUM_ROBOTS} [0=default], paused=${PAUSED}) on isolated ports (11641/11642)..."
exec roslaunch -p 11641 los_retrieval_gazebo los_gazebo_sim.launch \
  scene:="${SCENE}" \
  controller_mode:="${MODE}" \
  num_robots:="${NUM_ROBOTS}" \
  tag_suffix:="gui_live" \
  gui:=true \
  rviz:="${USE_RVIZ}" \
  paused:="${PAUSED}" \
  fast:=false \
  auto_shutdown:=false \
  control_dt:=0.05
