#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
export ROS_LOG_DIR="$root/log/runtime/ros2_tests"
mkdir -p "$ROS_LOG_DIR"
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-137}"
exec /usr/bin/python3 "$root/src/wbc/legged_wbc_controller/test/test_wbc_node.py" "$root/policies/go2_piper/deploy.yaml"
