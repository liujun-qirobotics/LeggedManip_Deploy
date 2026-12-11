#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/lib/common.sh"
if [[ ${1:-} == --help && $# == 1 ]]; then printf '%s\n' 'Usage: build_sim.sh [--mujoco-root PATH] [--headless]' 'Build the MuJoCo simulator, optional viewer, controller and tests.'; exit 0; fi
mujoco_root=${MUJOCO_ROOT:-/home/ub/sdk/mujoco-3.3.7}
viewer=ON
while (( $# )); do
 case "$1" in
  --mujoco-root) [[ $# -ge 2 ]] || { fail '--mujoco-root requires a path'; exit 1; }; mujoco_root=$2; shift 2;;
  --headless) viewer=OFF; shift;;
  *) fail "Unknown argument: $1"; exit 1;;
 esac
done
cd "$PROJECT_ROOT"
cmake --preset sim -S "$PROJECT_ROOT" -DMUJOCO_ROOT="$mujoco_root" -DBUILD_SIM_VIEWER="$viewer"
cmake --build --preset sim --parallel
