#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
output="${TMPDIR:-/tmp}/ar4-j1-host-test-$$"
trap 'rm -f "$output"' EXIT
flags=(-std=c++17 -Wall -Wextra -Werror -pedantic -fsanitize=undefined -fno-sanitize-recover=all -g)
"${CXX:-g++}" "${flags[@]}" host/test_j1.cpp -o "$output"
"$output"
"${CXX:-g++}" "${flags[@]}" -Ihost/stubs host/test_adapter.cpp -o "$output"
"$output"
