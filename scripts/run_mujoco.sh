#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
unset PYTHONPATH LD_LIBRARY_PATH CONDA_PREFIX CONDA_DEFAULT_ENV VIRTUAL_ENV
export PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
source /opt/ros/humble/setup.bash
source "${LIVOX_INSTALL:-/opt/sdk_lidar/livox_ros_driver2/install}/local_setup.bash"
source install/local_setup.bash

standalone=false
gamepad=true
mapping=false
skills=true
vision=true
source_mode=map
vision_args=()
navigation=true
sim_args=()
for arg in "$@"; do
  case "$arg" in
    --mapping) mapping=true ;;
    --navigation) navigation=true ;;
    --vision) vision=true; skills=true ;;
    --skills) skills=true; vision=false ;;
    --no-navigation) navigation=false ;;
    --teleop-only) navigation=false; skills=false; vision=false ;;
    --headless) sim_args+=(-p headless:=true) ;;
    --standalone) standalone=true ;;
    --no-gamepad) gamepad=false ;;
    --help|-h) echo "Usage: $0 [--mapping | --teleop-only | --skills] [--no-navigation] [--headless] [--standalone] [--no-gamepad] [simulator ROS arguments]"; exit 0 ;;
    *) sim_args+=("$arg") ;;
  esac
done
if $mapping || $standalone; then
  navigation=false
  skills=false
  vision=false
fi
if $vision; then
  source_mode=ggcnn
  sim_args+=(-p wrist_camera:=true)
  vision_args+=(-p tool_pose_topic:=/mujoco/sim/tool_pose)
fi
if $mapping; then sim_args+=(-p scene:=simulator/mujoco/home.xml); fi
common=(--ros-args -r __ns:=/mujoco --params-file "$PWD/simulator/config/mujoco.yaml")
sim=("$PWD/install/legged_mujoco_bridge/lib/legged_mujoco_bridge/mujoco_node" "${common[@]}" "${sim_args[@]}")
if $standalone; then exec "${sim[@]}"; fi

logs="$PWD/log/runtime/mujoco"
mkdir -p "$logs"
ctrl="$PWD/install/legged_wbc_controller/lib/legged_wbc_controller"
teleop="$PWD/install/legged_teleop/lib/legged_teleop"
config="$PWD/src/teleop/legged_teleop/config/teleop.yaml"
pids=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
start() {
  local name=$1
  shift
  "$@" >"$logs/$name.log" 2>&1 &
  pids+=("$!")
}
start wbc "$ctrl/wbc_node" "${common[@]}" -p "policy_config:=$PWD/policies/go2_piper/deploy.yaml"
nav_args=()
if $navigation; then
  nav_args=(-r /mujoco/wbc/input/navigation:=/cmd_vel)
  echo "QiNav navigation input enabled: /cmd_vel"
fi
start coordinator "$ctrl/command_coordinator" "${common[@]}" "${nav_args[@]}" -p "config:=$config"
if $skills; then
  # Keep QiNav's public Action names while isolating WBC under /mujoco.
  wbc_args=()
  for name in input/skill input/skill_gripper skill_session status skill_interruption; do
    wbc_args+=(-r "/wbc/$name:=/mujoco/wbc/$name")
  done
  start skills "$PWD/install/legged_skill_manager/lib/legged_skill_manager/skill_manager.py" \
    --ros-args --params-file "$PWD/simulator/config/mujoco.yaml" "${wbc_args[@]}" -p "config:=$config" \
    -p "skills_config:=$PWD/simulator/config/skills.yaml" \
    "${vision_args[@]}" -p "target_source:=$source_mode" -p base_pose_topic:=/mujoco/sim/base_pose
fi
if $vision; then
  start ggcnn "$PWD/scripts/run_ggcnn.sh"
  echo "Wrist RGB-D + GG-CNN enabled. See $logs/ggcnn.log"
fi
if $gamepad; then
  start gamepad "$teleop/gamepad_node" "${common[@]}" -p "config:=$config" -p "device:=${GAMEPAD_DEVICE:-/dev/input/js0}"
  echo "LB+Y WBC | LB+A Hold / Lie | LB+X Stand"
fi
echo "Status: /mujoco/wbc/status | Logs: $logs"
"${sim[@]}" > >(tee "$logs/simulation.log") 2>&1 &
pids+=("$!")
status=0
wait -n -p ended "${pids[@]}" || status=$?
if [[ "$ended" != "${pids[-1]}" || $status != 0 ]]; then
  echo "MuJoCo control stack stopped (PID $ended, exit $status). Check $logs" >&2
  exit 1
fi
