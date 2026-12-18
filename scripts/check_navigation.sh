#!/usr/bin/env bash
# Run in the foreground using USD libraries and system ROS serialization only.
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
isaac="${ISAAC_SIM_ROOT:-/home/ub/software/isaac-sim-5.1.0}"
env_root="${LEGGEDMANIP_CONDA_ROOT:-/home/ub/miniconda3}/envs/env_leggedmanip"
usd=("$isaac"/extscache/omni.usd.libs-*)
pip=("$isaac"/extscache/omni.kit.pip_archive-*/pip_prebundle)
LEGGED_SENSOR_DIR="$(mktemp -d /tmp/legged-check.XXXXXXXX)"
export LEGGED_SENSOR_DIR
trap 'rm -f "$LEGGED_SENSOR_DIR"/{vertices.npy,faces.npy,mesh.ready,reader.ready,samples}; rmdir "$LEGGED_SENSOR_DIR"' EXIT
export OMP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1
PYTHONPATH="$usd:$isaac/exts/omni.pip.compute/pip_prebundle:$pip:simulator/isaac" \
 LD_LIBRARY_PATH="$env_root/lib:$usd/bin:$isaac/kit" "$env_root/bin/python" -B - <<'PY'
from pathlib import Path
import os, yaml
from pxr import Usd
from navigation_stream import export_mesh
cfg = yaml.safe_load(Path('simulator/config/isaac.yaml').read_text())
export_mesh(Usd.Stage.Open(cfg['scene']), Path(os.environ['LEGGED_SENSOR_DIR']), cfg['navigation']['mesh'])
PY
source /opt/ros/humble/setup.bash
source "${LIVOX_INSTALL:-/opt/sdk_lidar/livox_ros_driver2/install}/local_setup.bash"
/usr/bin/python3 -B src/simulation/legged_isaac_bridge/test/check_navigation_pipeline.py
