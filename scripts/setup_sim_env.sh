#!/usr/bin/env bash
# Load in a Bash terminal. No nodes or hardware drivers are started here.
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    echo '请在当前 Bash 终端执行 source scripts/setup_sim_env.sh' >&2
    exit 1
fi

_leggedmanip_setup_sim_env() {
    local root setup
    root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)" || return 1
    local -a setups=(
        /opt/ros/humble/setup.bash
        "${LIVOX_INSTALL:-/opt/sdk_lidar/livox_ros_driver2/install}/local_setup.bash"
        "${QINAV_WS:-/home/ub/xjy/QiNav_ws}/install/local_setup.bash"
        "$root/install/local_setup.bash"
    )
    for setup in "${setups[@]}"; do
        if [[ ! -r "$setup" ]]; then
            printf '找不到环境文件 %s\n' "$setup" >&2
            return 1
        fi
    done
    export PYTHONDONTWRITEBYTECODE=1
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-50}"
    export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
    export MANAGE_LIVOX_DRIVER=false
    export MAPS_DIR="$root/maps/2d"
    mkdir -p "$MAPS_DIR" || return 1
    for setup in "${setups[@]}"; do
        source "$setup" || return 1
    done
    printf 'ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=%s MANAGE_LIVOX_DRIVER=%s\nMAPS_DIR=%s\n' \
        "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY" "$MANAGE_LIVOX_DRIVER" "$MAPS_DIR"
}
if _leggedmanip_setup_sim_env; then
    unset -f _leggedmanip_setup_sim_env
else
    unset -f _leggedmanip_setup_sim_env
    return 1
fi
