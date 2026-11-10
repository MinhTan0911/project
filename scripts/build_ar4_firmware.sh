#!/usr/bin/env bash
# Compile only. Deliberately contains no upload command or port discovery.
set -euo pipefail
cd "$(dirname "$0")/.."
python3 scripts/prepare_ar4_firmware.py
ar4_cli="${AR4_ARDUINO_CLI:-arduino-cli}"
ar4_config=()
if [[ -n "${AR4_ARDUINO_CONFIG:-}" ]]; then
  ar4_config=(--config-file "$AR4_ARDUINO_CONFIG")
fi
"$ar4_cli" compile "${ar4_config[@]}" --fqbn teensy:avr:teensy41 \
  --libraries "$PWD/firmware/generated/libraries" \
  --build-path "$PWD/firmware/build/cache" \
  --output-dir "$PWD/firmware/build/ar4_mks_bridge" \
  "$PWD/firmware/ar4_mks_bridge"
