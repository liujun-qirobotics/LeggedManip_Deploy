#!/usr/bin/env bash
# Offline only. Do not source QiNav overlays or execute its launch files.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/humble/setup.bash
source "${LIVOX_INSTALL:-/opt/sdk_lidar/livox_ros_driver2/install}/local_setup.bash"
exec /usr/bin/python3 -B "$root/src/simulation/legged_isaac_bridge/test/check_qinav_contract.py" "${QINAV_WS:-/home/ub/xjy/QiNav_ws}"
