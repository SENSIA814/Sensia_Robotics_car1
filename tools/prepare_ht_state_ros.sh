#!/usr/bin/env bash
set -eo pipefail
: "${HT_MSG_SRC:?Set HT_MSG_SRC to the manufacturer-provided robot_ros2_msgs package directory}"
package_dir="$(cd "$HT_MSG_SRC" && pwd)"
if [[ ! -f "$package_dir/package.xml" ]]; then
  echo 'Missing package.xml in HT_MSG_SRC.' >&2
  exit 2
fi
workspace="${HT_ROS_WS:-${XDG_CACHE_HOME:-$HOME/.cache}/sensia-car1/ros2_ws}"
mkdir -p "$workspace"
cd "$workspace"
source /opt/ros/humble/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths "$package_dir" \
  --packages-select robot_ros2_msgs --executor sequential --cmake-args -DBUILD_TESTING=OFF
source "$workspace/install/setup.bash"
python3 -c 'from robot_ros2_msgs.msg import ChassisState'
