#!/usr/bin/env bash
set -euo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
sudo install -m 0644 "$workspace/src/ros2_astra_camera/astra_camera/scripts/56-orbbec-usb.rules" /etc/udev/rules.d/56-orbbec-usb.rules
sudo udevadm control --reload-rules
printf '%s\n' 'USB rules installed. Unplug and reconnect the camera before launching.'
