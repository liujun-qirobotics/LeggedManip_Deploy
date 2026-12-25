#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=1 MANAGE_LIVOX_DRIVER=false
isaac_root="${ISAAC_SIM_ROOT:-/home/ub/software/isaac-sim-5.1.0}"
conda_root="${LEGGEDMANIP_CONDA_ROOT:-/home/ub/miniconda3}"
config_file="$root/simulator/config/isaac.yaml"
args=("$@")
for ((i=0; i<${#args[@]}; i++)); do
 if [[ "${args[$i]}" == --config && $((i+1)) -lt ${#args[@]} ]]; then config_file="${args[$((i+1))]}";
 elif [[ "${args[$i]}" == --config=* ]]; then config_file="${args[$i]#--config=}"; fi
done
ground_height=$(/usr/bin/python3 -c 'import sys,yaml; print(float(yaml.safe_load(open(sys.argv[1]))["ground_height"]))' "$config_file")
feedback_timeout=$(/usr/bin/python3 -c 'import sys,yaml; print(float(yaml.safe_load(open(sys.argv[1])).get("feedback_timeout", 0.1)))' "$config_file")
cmd_vel_topic=$(/usr/bin/python3 - "$config_file" <<'PYTHON'
import re, sys, yaml
with open(sys.argv[1]) as stream:
    topic = yaml.safe_load(stream).get('navigation', {}).get('cmd_vel_topic', '/cmd_vel')
if not isinstance(topic, str) or not re.fullmatch(r'(/[a-zA-Z_][a-zA-Z_0-9]*)+', topic):
    raise SystemExit('navigation.cmd_vel_topic must be an absolute ROS topic name')
print(topic)
PYTHON
)
echo "Simulation ROS domain=$ROS_DOMAIN_ID localhost=$ROS_LOCALHOST_ONLY navigation=$cmd_vel_topic"
mkdir -p "$root/log/runtime/isaac"
# ROS 2 executables run in their own system-Python environment.
(
 unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
 export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
 source /opt/ros/humble/setup.bash
 source "$root/install/setup.bash"
 exec "$root/install/legged_isaac_bridge/lib/legged_isaac_bridge/isaac_adapter"
) >"$root/log/runtime/isaac/adapter.log" 2>&1 &
adapter_pid=$!
(
 unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
 export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
 source /opt/ros/humble/setup.bash
 source "$root/install/setup.bash"
 # Initial EE world height is adjusted to the supplied 1205 ground elevation.
 exec "$root/install/legged_wbc_controller/lib/legged_wbc_controller/wbc_node" --ros-args -p "policy_config:=$root/policies/go2_piper/deploy.yaml" -p "ground_height:=$ground_height" -p "feedback_timeout:=$feedback_timeout"
) >"$root/log/runtime/isaac/wbc.log" 2>&1 &
wbc_pid=$!
(
 unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
 export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
 source /opt/ros/humble/setup.bash
 source "$root/install/setup.bash"
 exec "$root/install/legged_wbc_controller/lib/legged_wbc_controller/command_coordinator" --ros-args -r "/wbc/input/navigation:=$cmd_vel_topic" -p "config:=$root/src/teleop/legged_teleop/config/teleop.yaml" -p "ground_height:=$ground_height"
) >"$root/log/runtime/isaac/coordinator.log" 2>&1 &
coordinator_pid=$!
(
 unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
 export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
 source /opt/ros/humble/setup.bash
 source "$root/install/setup.bash"
 exec "$root/install/legged_skill_manager/lib/legged_skill_manager/skill_manager.py" --ros-args -p "ground_height:=$ground_height" -p "config:=$root/src/teleop/legged_teleop/config/teleop.yaml" -p "skills_config:=$root/simulator/config/skills.yaml"
) >"$root/log/runtime/isaac/skills.log" 2>&1 &
skill_pid=$!
(
 unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
 export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
 source /opt/ros/humble/setup.bash
 source "$root/install/setup.bash"
 exec "$root/install/legged_teleop/lib/legged_teleop/gamepad_node" --ros-args -p "config:=$root/src/teleop/legged_teleop/config/teleop.yaml" -p "ground_height:=$ground_height" -p "device:=${GAMEPAD_DEVICE:-/dev/input/js0}"
) >"$root/log/runtime/isaac/gamepad.log" 2>&1 &
gamepad_pid=$!
sim_pid=
camera_pid=
ggcnn_pid=
nav_pid=
nav_dir=
cleanup(){
 trap - EXIT INT TERM
 local p watchdog
 local children=("$adapter_pid" "$wbc_pid" "$gamepad_pid" "$coordinator_pid" "$skill_pid")
 if [[ -n "$sim_pid" ]]; then children+=("$sim_pid"); fi
 if [[ -n "$camera_pid" ]]; then children+=("$camera_pid"); fi
 if [[ -n "$ggcnn_pid" ]]; then children+=("$ggcnn_pid"); fi
 if [[ -n "$nav_pid" ]]; then children+=("$nav_pid"); fi
 for p in "${children[@]}"; do kill "$p" 2>/dev/null || true; done
 ( sleep 5; for p in "${children[@]}"; do kill -KILL "$p" 2>/dev/null || true; done ) &
 watchdog=$!
 for p in "${children[@]}"; do wait "$p" 2>/dev/null || true; done
 kill "$watchdog" 2>/dev/null || true
 wait "$watchdog" 2>/dev/null || true
 if [[ -n "$nav_dir" ]]; then
  rm -f "$nav_dir"/{samples,mesh.ready,reader.ready,vertices.npy,faces.npy}
  rmdir "$nav_dir" || true
 fi
}
trap cleanup EXIT INT TERM
if /usr/bin/python3 -c 'import sys,yaml; sys.exit(not yaml.safe_load(open(sys.argv[1])).get("navigation",{}).get("enabled",False))' "$config_file"; then
 nav_dir=$(mktemp -d /tmp/legged-navigation.XXXXXXXX)
 export LEGGED_SENSOR_DIR="$nav_dir"
 mkfifo "$nav_dir/samples"
 (
  unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
  export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
  export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  source /opt/ros/humble/setup.bash
  source "${LIVOX_INSTALL:-/opt/sdk_lidar/livox_ros_driver2/install}/local_setup.bash"
  exec /usr/bin/python3 -u "$root/install/legged_isaac_bridge/lib/legged_isaac_bridge/navigation_publisher.py" --config "$config_file"
 ) >"$root/log/runtime/isaac/navigation.log" 2>&1 &
 nav_pid=$!
fi
# Start perception before activating Isaac's separate Python environment.
camera_mode=$(/usr/bin/python3 - "$config_file" <<'PYTHON'
import sys, yaml
with open(sys.argv[1]) as stream:
    cfg = yaml.safe_load(stream).get('cameras', {})
print('off' if not cfg.get('enabled') else 'rgbd' if
      cfg.get('wrist', {}).get('enabled') and cfg.get('depth') else 'camera')
PYTHON
)
camera_args=()
for arg in "$@"; do
 case "$arg" in
  --wrist-camera) camera_mode=rgbd; camera_args+=("$arg") ;;
  --head-camera) if [[ "$camera_mode" == off ]]; then camera_mode=camera; fi; camera_args+=("$arg") ;;
 esac
done
if [[ "$camera_mode" == rgbd ]]; then
 "$root/scripts/run_ggcnn.sh" >"$root/log/runtime/isaac/ggcnn.log" 2>&1 &
 ggcnn_pid=$!
 echo "Starting GG-CNN for wrist RGB-D. Log: log/runtime/isaac/ggcnn.log"
fi
source "$conda_root/etc/profile.d/conda.sh"
conda activate env_leggedmanip
source "$isaac_root/setup_conda_env.sh"
bridge="$isaac_root/exts/isaacsim.ros2.bridge/humble"
export ROS_DISTRO=humble RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTHONPATH="$bridge/rclpy${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$bridge/lib:$CONDA_PREFIX/lib/python3.11/site-packages/nvidia/cusparselt/lib:$isaac_root/exts/omni.isaac.ml_archive/pip_prebundle/nvidia/cuda_cupti/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
if [[ "$camera_mode" != off ]]; then
 (
  unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
  export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
  source /opt/ros/humble/setup.bash
  exec /usr/bin/python3 "$root/install/legged_isaac_bridge/lib/legged_isaac_bridge/camera_publisher.py" --config "$config_file" "${camera_args[@]}"
 ) >"$root/log/runtime/isaac/camera.log" 2>&1 &
 camera_pid=$!
fi
python "$root/simulator/isaac/run_sim.py" "$@" &
sim_pid=$!
while true; do
 processes=("$adapter_pid" "$wbc_pid" "$gamepad_pid" "$coordinator_pid" "$skill_pid" "$sim_pid")
 if [[ -n "$camera_pid" ]]; then processes+=("$camera_pid"); fi
 if [[ -n "$ggcnn_pid" ]]; then processes+=("$ggcnn_pid"); fi
 if [[ -n "$nav_pid" ]]; then processes+=("$nav_pid"); fi
 status=0
 wait -n -p exited_pid "${processes[@]}" || status=$?
 if [[ -n "$ggcnn_pid" && "${exited_pid:-}" == "$ggcnn_pid" ]]; then
  echo "GG-CNN exited (status $status); visual grasp unavailable. Check log/runtime/isaac/ggcnn.log. WBC and simulation continue." >&2
  ggcnn_pid=
  continue
 fi
 if [[ -n "$nav_pid" && "${exited_pid:-}" == "$nav_pid" ]]; then
  echo "Navigation sensor process exited (status $status). Check log/runtime/isaac/navigation.log." >&2
  nav_pid=
  if [[ ! -f "$nav_dir/reader.ready" ]]; then exit 1; fi
  continue
 fi
 if [[ -n "$camera_pid" && "${exited_pid:-}" == "$camera_pid" ]]; then
  echo "Camera ROS publisher exited (status $status); WBC and simulation continue. Check log/runtime/isaac/camera.log." >&2
  camera_pid=
  continue
 fi
 if [[ "${exited_pid:-}" == "$sim_pid" && "$status" == 0 ]]; then exit 0; fi
 echo "A simulation or controller process exited (status $status)" >&2
 if [[ "$status" == 0 ]]; then exit 1; else exit "$status"; fi
done
