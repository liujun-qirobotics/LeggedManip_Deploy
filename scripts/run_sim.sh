#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/lib/common.sh"
if [[ ${1:-} == --help && $# == 1 ]]; then
  printf '%s\n' 'Usage: run_sim.sh [--config YAML] [--model PATH] [--headless] [--gamepad DEVICE | --no-gamepad]' 'Scene and simulation settings are loaded from simulator/config/simulation.yaml by default.'
  exit 0
fi
model=${GO2_PIPER_SIM_MODEL:-}
gamepad=
gamepad_selection=auto
headless=-1
sim_config="$PROJECT_ROOT/simulator/config/simulation.yaml"
while (( $# )); do
  case "$1" in
    --model) [[ $# -ge 2 ]] || { fail '--model requires a path'; exit 1; }; model=$2; shift 2;;
    --config) [[ $# -ge 2 ]] || { fail '--config requires a path'; exit 1; }; sim_config=$2; shift 2;;
    --headless) headless=1; shift;;
    --gamepad) [[ $# -ge 2 ]] || { fail '--gamepad requires a path'; exit 1; }; [[ $gamepad_selection == auto ]] || { fail 'Select only one of --gamepad or --no-gamepad'; exit 1; }; gamepad=$2; gamepad_selection=explicit; shift 2;;
    --no-gamepad) [[ $gamepad_selection == auto ]] || { fail 'Select only one of --gamepad or --no-gamepad'; exit 1; }; gamepad_selection=disabled; shift;;
    *) fail "Unknown argument: $1"; exit 1;;
  esac
done
[[ -f "$sim_config" ]] || { fail "Simulation configuration not found: $sim_config"; exit 1; }
sim_config=$(realpath "$sim_config")
config_tool="$PROJECT_ROOT/build/sim/simulator/sim_config_tool"
[[ -x "$config_tool" ]] || { fail "Missing $config_tool; run scripts/build_sim.sh"; exit 1; }
config_scene=$(env -u LD_LIBRARY_PATH "$config_tool" "$sim_config" scene) || exit 1
sim_steps=$(env -u LD_LIBRARY_PATH "$config_tool" "$sim_config" steps) || exit 1
controller_ticks=$(env -u LD_LIBRARY_PATH "$config_tool" "$sim_config" ticks) || exit 1
if (( headless < 0 )); then viewer_enabled=$(env -u LD_LIBRARY_PATH "$config_tool" "$sim_config" viewer) || exit 1; headless=$((1-viewer_enabled)); fi
if [[ -z "$model" ]]; then model=$config_scene; fi
model=$(realpath -m "$model")
if [[ $gamepad_selection == auto ]]; then
  shopt -s nullglob
  devices=(/dev/input/js[0-9]*)
  shopt -u nullglob
  if (( ${#devices[@]} == 1 )); then
    gamepad=${devices[0]}
  elif (( ${#devices[@]} > 1 )); then
    fail "Multiple joysticks found: ${devices[*]}; select one with --gamepad DEVICE or use --no-gamepad"
    exit 1
  fi
fi
if [[ -n "$gamepad" ]]; then
  [[ -r "$gamepad" ]] || { fail "Gamepad not readable: $gamepad"; exit 1; }
fi
[[ -f "$model" ]] || { fail "MuJoCo model not found: $model (use --model PATH)"; exit 1; }
sim="$PROJECT_ROOT/build/sim/simulator/sim_state_publisher"
controller="$PROJECT_ROOT/build/sim/controller/sim_mode_controller"
client="$PROJECT_ROOT/build/sim/controller/sim_mode_client"
viewer="$PROJECT_ROOT/build/sim/simulator/sim_viewer"
for exe in "$sim" "$controller" "$client"; do [[ -x "$exe" ]] || { fail "Missing $exe; run scripts/build_sim.sh"; exit 1; }; done
if (( ! headless )); then
  [[ -x "$viewer" ]] && grep -q "^BUILD_SIM_VIEWER:BOOL=ON$" "$PROJECT_ROOT/build/sim/CMakeCache.txt" || { fail 'Viewer not built; run scripts/build_sim.sh or use --headless'; exit 1; }
  [[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]] || { fail 'No graphical display available; use --headless'; exit 1; }
fi
mkdir -p "$PROJECT_ROOT/logs"
sim_pid= ctl_pid= viewer_pid= log_pid=
cleanup() {
  trap - EXIT INT TERM
  for pid in "$viewer_pid" "$ctl_pid" "$sim_pid" "$log_pid"; do [[ -n "$pid" ]] && kill "$pid" 2>/dev/null || true; done
  for pid in "$viewer_pid" "$ctl_pid" "$sim_pid" "$log_pid"; do [[ -n "$pid" ]] && wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
sim_args=("$model" "$sim_steps" --accept-sim-commands --initial-stand --visualization --sim-config "$sim_config")
env -u LD_LIBRARY_PATH "$sim" "${sim_args[@]}" >"$PROJECT_ROOT/logs/sim.log" 2>&1 & sim_pid=$!
controller_args=(--sim-service "$PROJECT_ROOT/policies/go2_piper/deploy.yaml" "$controller_ticks")
if [[ -n "$gamepad" ]]; then
  controller_args+=(--gamepad "$gamepad" --teleop-config "$PROJECT_ROOT/config/teleop.yaml")
fi
controller_args+=(--sim-config "$sim_config")
env -u LD_LIBRARY_PATH "$controller" "${controller_args[@]}" >"$PROJECT_ROOT/logs/controller.log" 2>&1 & ctl_pid=$!
ready=0
for ((attempt=0;attempt<5;++attempt)); do
  kill -0 "$sim_pid" 2>/dev/null && kill -0 "$ctl_pid" 2>/dev/null || break
  if env -u LD_LIBRARY_PATH "$client" status >/dev/null 2>&1; then ready=1; break; fi
done
if (( ! ready )); then fail "Simulation service failed to start; check logs/sim.log and logs/controller.log"; exit 1; fi
if (( ! headless )); then
  env -u LD_LIBRARY_PATH "$viewer" "$model" >"$PROJECT_ROOT/logs/viewer.log" 2>&1 & viewer_pid=$!
fi
printf '%s\n' 'Simulation mode service ready on loopback Domain 1. Policy is inactive until an explicit request.'
printf 'Configuration: %s\nScene: %s\n' "$sim_config" "$model"
if [[ -n "$gamepad" ]]; then
  printf 'Gamepad: %s (LB+Y: WBC; LB+A: Hold, then LB+A: Lie; LB+X: Stand).\n' "$gamepad"
else
  printf '%s\n' 'Gamepad: disabled or no joystick detected; use --gamepad DEVICE to select one.'
fi
printf 'Mode commands: env -u LD_LIBRARY_PATH %s/build/sim/controller/sim_mode_client {status|rl|hold|lie|stand}\n' "$PROJECT_ROOT"
printf '%s\n' 'Logs: logs/sim.log and logs/controller.log; press Ctrl+C to stop.'
tail -n +1 --follow=name --sleep-interval=0.2 "$PROJECT_ROOT/logs/controller.log" & log_pid=$!
set +e
pids=("$sim_pid" "$ctl_pid")
if [[ -n "$viewer_pid" ]]; then pids+=("$viewer_pid"); fi
wait -n "${pids[@]}"
status=$?
set -e
printf 'A required simulation process exited (status %s).\n' "$status" >&2
if (( status != 0 )); then
  printf '%s\n' 'Recent controller log:' >&2
  tail -n 25 "$PROJECT_ROOT/logs/controller.log" >&2
  printf '%s\n' 'Recent simulator/viewer logs:' >&2
  tail -n 10 "$PROJECT_ROOT/logs/sim.log" "$PROJECT_ROOT/logs/viewer.log" 2>/dev/null >&2 || true
fi
exit "$status"
