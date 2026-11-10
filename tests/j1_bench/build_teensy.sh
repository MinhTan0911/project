#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
cli="${AR4_ARDUINO_CLI:-arduino-cli}"
args=()
if [[ -n "${AR4_ARDUINO_CONFIG:-}" ]]; then args+=(--config-file "$AR4_ARDUINO_CONFIG"); fi
build_dir="$(mktemp -d "${TMPDIR:-/tmp}/ar4-j1-build.XXXXXX")"
# Compile only. No board list, port discovery, upload, or hardware connection.
"$cli" "${args[@]}" compile --fqbn teensy:avr:teensy41:usb=serial --build-path "$build_dir" ar4_j1_test
printf 'Compile-only artifacts: %s\n' "$build_dir"
