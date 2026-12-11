#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/lib/common.sh"
if [[ ${1:-} == --help && $# == 1 ]]; then
  printf '%s\n' 'Usage: install_sim.sh [--mujoco-root PATH] [--headless]' 'Install common dependencies and optional GLFW/OpenGL packages; verify an existing MuJoCo SDK.'
  exit 0
fi
mujoco_root=${MUJOCO_ROOT:-/home/ub/sdk/mujoco-3.3.7}
viewer=1
while (( $# )); do
 case "$1" in
  --mujoco-root) [[ $# -ge 2 ]] || { fail '--mujoco-root requires a path'; exit 1; }; mujoco_root=$2; shift 2;;
  --headless) viewer=0; shift;;
  *) fail "Unknown argument: $1"; exit 1;;
 esac
done
check_platform
install_system_deps
check_common_deps
[[ -f "$mujoco_root/include/mujoco/mujoco.h" && -e "$mujoco_root/lib/libmujoco.so" ]] || { fail "MuJoCo SDK missing at $mujoco_root"; exit 1; }
if (( viewer )); then install_apt_packages libglfw3-dev libgl1-mesa-dev; fi
printf 'MuJoCo SDK found: %s\n' "$mujoco_root"
install_common_deps
printf '%s\n' 'Common dependencies installed under third_party/installed; MuJoCo SDK verified.'
