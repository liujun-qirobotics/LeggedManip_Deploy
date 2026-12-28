#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
source /opt/ros/humble/setup.bash
source "${LIVOX_INSTALL:-/opt/sdk_lidar/livox_ros_driver2/install}/local_setup.bash"
cd "$root"
case "${1:-}" in
  "") targets=() ;;
  --mujoco) targets=(--packages-up-to legged_mujoco_bridge legged_wbc_controller legged_skill_manager legged_ggcnn) ;;
  *) echo "Usage: $0 [--mujoco]" >&2; exit 2 ;;
esac
colcon build --base-paths src "${targets[@]}" --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
