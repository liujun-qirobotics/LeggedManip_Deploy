#!/usr/bin/env bash
# Run as the desktop user after setting ~/.qi_nav_env.sh. No navigation goals are sent.
set -eo pipefail
cd "$(dirname "$0")/.."
(
  source "$HOME/.qi_nav_env.sh" >/dev/null
  if [[ $ROS_DOMAIN_ID != 0 || $ROS_LOCALHOST_ONLY != 1 || $MANAGE_LIVOX_DRIVER != false || $ROBOT_TYPE != unitree_go2 ]]; then
    echo "Check ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY, MANAGE_LIVOX_DRIVER and ROBOT_TYPE in ~/.qi_nav_env.sh" >&2
    exit 1
  fi
)
services=(qi-nav-server qi-mqtt-gateway mqtt-adapter pcl-relay)
for unit in "${services[@]}"; do
  systemctl cat "$unit.service" >/dev/null
done
sudo -v
for unit in mqtt-adapter pcl-relay; do
  dir="/etc/systemd/system/$unit.service.d"
  file="$dir/90-legged-sim.conf"
  settings=$'[Service]\nEnvironment=ROS_DOMAIN_ID=0\nEnvironment=ROS_LOCALHOST_ONLY=1'
  if [[ -f $file ]] && ! printf '%s\n' "$settings" | cmp -s - "$file"; then
    echo "Unexpected settings in $file, refusing to overwrite" >&2
    exit 1
  fi
  sudo install -d -m 0755 "$dir"
  printf '%s\n' "$settings" | sudo tee "$file" >/dev/null
done
sudo systemctl daemon-reload
sudo systemctl restart "${services[@]}"
echo "Waiting for QiNav startup delays..."
sleep 18
for unit in "${services[@]}"; do
  printf '%s: ' "$unit"
  systemctl is-active "$unit.service"
done
