#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
isaac_root="${ISAAC_SIM_ROOT:-/home/ub/software/isaac-sim-5.1.0}"
conda_root="${LEGGEDMANIP_CONDA_ROOT:-/home/ub/miniconda3}"
config_file="$root/simulator/config/isaac.yaml"
args=("$@")
for ((i=0; i<${#args[@]}; i++)); do
 if [[ "${args[$i]}" == --config && $((i+1)) -lt ${#args[@]} ]]; then config_file="${args[$((i+1))]}"; fi
done
ground_height=$(/usr/bin/python3 -c 'import sys,yaml; print(float(yaml.safe_load(open(sys.argv[1]))["ground_height"]))' "$config_file")
mkdir -p "$root/logs/isaac"
# ROS 2 executables run in their own system-Python environment.
(
 unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
 export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
 source /opt/ros/humble/setup.bash
 source "$root/build/ros2/install/setup.bash"
 exec "$root/build/ros2/install/legged_wbc_controller/lib/legged_wbc_controller/isaac_adapter"
) >"$root/logs/isaac/adapter.log" 2>&1 &
adapter_pid=$!
(
 unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
 export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
 source /opt/ros/humble/setup.bash
 source "$root/build/ros2/install/setup.bash"
 # Initial EE world height is adjusted to the supplied 1205 ground elevation.
 exec "$root/build/ros2/install/legged_wbc_controller/lib/legged_wbc_controller/wbc_node" --ros-args -p "policy_config:=$root/policies/go2_piper/deploy.yaml" -p "ground_height:=$ground_height"
) >"$root/logs/isaac/wbc.log" 2>&1 &
wbc_pid=$!
sim_pid=
cleanup(){
 trap - EXIT INT TERM
 local p
 for p in "$adapter_pid" "$wbc_pid" ${sim_pid:+"$sim_pid"}; do kill "$p" 2>/dev/null || true; done
 for p in "$adapter_pid" "$wbc_pid" ${sim_pid:+"$sim_pid"}; do wait "$p" 2>/dev/null || true; done
}
trap cleanup EXIT INT TERM
source "$conda_root/etc/profile.d/conda.sh"
conda activate env_leggedmanip
source "$isaac_root/setup_conda_env.sh"
bridge="$isaac_root/exts/isaacsim.ros2.bridge/humble"
export ROS_DISTRO=humble RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTHONPATH="$bridge/rclpy${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$bridge/lib:$CONDA_PREFIX/lib/python3.11/site-packages/nvidia/cusparselt/lib:$isaac_root/exts/omni.isaac.ml_archive/pip_prebundle/nvidia/cuda_cupti/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
python "$root/simulator/isaac/run_sim.py" "$@" &
sim_pid=$!
if wait -n -p exited_pid "$adapter_pid" "$wbc_pid" "$sim_pid"; then
 if [[ "$exited_pid" != "$sim_pid" ]]; then echo "A ROS 2 controller process exited unexpectedly" >&2; exit 1; fi
else
 status=$?; echo "Simulation process exited with status $status" >&2; exit "$status"
fi
