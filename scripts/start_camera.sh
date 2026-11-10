#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
export ROS_LOG_DIR="$workspace/log/camera"
exec ros2 launch astra_camera astra_pro_jazzy.launch.py "$@"
