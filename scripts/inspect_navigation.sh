#!/usr/bin/env bash
# Passive topic inspection. No control, launch or map commands.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "${LIVOX_INSTALL:-/opt/sdk_lidar/livox_ros_driver2/install}/local_setup.bash"
source "$root/install/setup.bash"
exec /usr/bin/python3 "$root/scripts/inspect_navigation.py"
