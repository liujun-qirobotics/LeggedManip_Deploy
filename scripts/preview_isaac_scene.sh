#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
isaac_root="${ISAAC_SIM_ROOT:-/home/ub/software/isaac-sim-5.1.0}"
conda_root="${LEGGEDMANIP_CONDA_ROOT:-/home/ub/miniconda3}"
source "$conda_root/etc/profile.d/conda.sh"
conda activate env_leggedmanip
source "$isaac_root/setup_conda_env.sh"
export LD_LIBRARY_PATH="$CONDA_PREFIX/lib/python3.11/site-packages/nvidia/cusparselt/lib:$isaac_root/exts/omni.isaac.ml_archive/pip_prebundle/nvidia/cuda_cupti/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec python "$root/tools/isaac/preview_scene.py" "$@"
