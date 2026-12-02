#!/usr/bin/env bash
set -eo pipefail
project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$project_root"
for option in "$@"; do
  case "$option" in
    --demo|--help|-h) exec python3 -m ht_experiment.console "$@" ;;
  esac
done
: "${HT_CAN_SERIAL:?Set HT_CAN_SERIAL to your USB2CAN serial number}"
target="${HT_SSH_TARGET:-s600}"
if [[ ! "$target" =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.@-]*$ ]]; then
  echo 'Set HT_SSH_TARGET to an SSH alias or user@host.' >&2
  exit 2
fi
if [[ -z "${ROS_DISTRO:-}" ]]; then
  source /opt/ros/humble/setup.bash
fi
if ! python3 -c 'import robot_ros2_msgs.msg' 2>/dev/null; then
  workspace="${HT_ROS_WS:-${XDG_CACHE_HOME:-$HOME/.cache}/sensia-car1/ros2_ws}"
  if [[ ! -f "$workspace/install/setup.bash" ]]; then
    bash "$project_root/tools/prepare_ht_state_ros.sh"
  fi
  source "$workspace/install/setup.bash"
fi
export ROS_LOCALHOST_ONLY=1
if ! ssh -S '~/.ssh/ht-car1-%C' -O check "$target" 2>/dev/null; then
  ssh -M -S '~/.ssh/ht-car1-%C' -o ControlPersist=1800 -o ConnectTimeout=8 \
    -o ServerAliveInterval=3 -o ServerAliveCountMax=2 -o StrictHostKeyChecking=yes "$target" true
fi
exec python3 -m ht_experiment.console "$@"
