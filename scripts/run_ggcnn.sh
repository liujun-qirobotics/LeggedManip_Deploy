#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"
unset PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY=1
export MPLCONFIGDIR="$root/log/runtime/ggcnn/matplotlib"
mkdir -p "$MPLCONFIGDIR"
python="${GGCNN_PYTHON:-$HOME/miniconda3/envs/py310/bin/python}"
runner=install/legged_ggcnn/lib/legged_ggcnn/preview.py
[[ -x "$python" ]] || { echo "Set GGCNN_PYTHON to Python 3.10 with torch, ultralytics and OpenCV"; exit 1; }
[[ -f "$runner" ]] || { echo "Run ./scripts/build.sh first"; exit 1; }
[[ -s third_party/downloads/ggcnn_weights_cornell.zip && -s third_party/downloads/yolo26n-seg.pt ]] || { echo 'Run ./scripts/setup_ggcnn.sh first'; exit 1; }
exec "$python" "$runner" --weights "$root/third_party/downloads" "$@"
