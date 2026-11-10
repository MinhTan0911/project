#!/usr/bin/env bash
# Mock only. Needs local DDS sockets; never opens a device or flashes firmware.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_HOME=/tmp/ar4-test-ros-home
export ROS_LOG_DIR=/tmp/ar4-ros-test-logs
export ROS_DOMAIN_ID=175
colcon test --packages-select ar4_hardware --ctest-args --output-on-failure "$@"
colcon test-result --test-result-base build/ar4_hardware --verbose
