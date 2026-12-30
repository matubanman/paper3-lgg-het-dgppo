#!/usr/bin/env bash
# Run headless Gazebo 11 ODE rigid-body verification on isolated ROS/Gazebo ports.
# Supported scenes:
#   office | willowgarage_west | willowgarage_east | ward_clinic | turtlebot3_house | aws_hospital | robocup_indoor |
#   forest | forest_thin | barn_mid | ego_swarm_8 | obstacles | open
# Usage:
#   ./run_gazebo_headless.sh <scene> <seed> <mode:refined|apf_los|legacy> [num_robots] [ros_port] [gz_port]
#   ./run_gazebo_headless.sh office 0 refined 6

set -eo pipefail
SCENE="${1:-office}"
SEED="${2:-0}"
MODE="${3:-refined}"
ARG4="${4:-0}"
if [[ "${ARG4}" =~ ^[0-9]+$ ]] && (( ARG4 < 1000 )); then
  NUM_ROBOTS="${ARG4}"
  ROS_PORT="${5:-11651}"
  GZ_PORT="${6:-11652}"
else
  NUM_ROBOTS="${NUM_ROBOTS:-0}"
  ROS_PORT="${4:-11651}"
  GZ_PORT="${5:-11652}"
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/noetic/setup.bash
source "${SCRIPT_DIR}/catkin_ws/devel/setup.bash"

python3 -c "import sys; sys.path.insert(0, '${SCRIPT_DIR}'); from public_room_scenes import ensure_public_room_world_files; ensure_public_room_world_files()"

export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH="/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/hospital/models:/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/bookstore/bookstore/models:/home/c216/shiyan/src/worlds/gazebo_maps-master/exploration_complex:/home/c216/XTDrone/sitl_config/models:${GAZEBO_MODEL_PATH:-}"
export ROS_MASTER_URI="http://127.0.0.1:${ROS_PORT}"
export GAZEBO_MASTER_URI="http://127.0.0.1:${GZ_PORT}"
export GAZEBO_IP="127.0.0.1"
export IGN_PARTITION="los_retrieval_${GZ_PORT}"
export IGN_IP="127.0.0.1"

echo "Running headless Gazebo 11 ODE simulation: scene=${SCENE}, seed=${SEED}, mode=${MODE}, num_robots=${NUM_ROBOTS} [0=default] (ports ${ROS_PORT}/${GZ_PORT})..."
roslaunch -p "${ROS_PORT}" los_retrieval_gazebo los_gazebo_sim.launch \
  scene:="${SCENE}" \
  controller_mode:="${MODE}" \
  num_robots:="${NUM_ROBOTS}" \
  seed:="${SEED}" \
  gui:=false \
  rviz:=false \
  fast:=true \
  auto_shutdown:=true \
  control_dt:=0.05
