#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/setup_sim_env.sh
work_dir=$(mktemp -d "$MAPS_DIR/mj_slam_XXXXXXXX")
exec ros2 launch "$PWD/scripts/mujoco_mapping.launch.py" map_dir:="$work_dir"
