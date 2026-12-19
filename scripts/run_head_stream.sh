#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source install/setup.bash
exec ros2 run legged_camera_streamer camera_streamer --ros-args \
  --params-file src/perception/legged_camera_streamer/config/streamer.yaml "$@"
