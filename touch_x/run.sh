#!/usr/bin/env bash
set -euo pipefail
source "$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/env.sh"
case "${1:-check}" in
  setup) exec Touch_Setup ;;
  diagnostic) exec Touch_Diagnostic ;;
  build)
    g++ -Dlinux -std=c++17 -Wall -Wextra -Wno-unknown-pragmas -Wno-attributes -O2 \
      -I "$TOUCH_X_ROOT/vendor/openhaptics_3.4-0-developer-edition-amd64/usr/include" \
      "$TOUCH_X_ROOT/check_input.cpp" \
      -L "$TOUCH_X_ROOT/vendor/openhaptics_3.4-0-developer-edition-amd64/usr/lib" \
      -lHD -pthread -o "$TOUCH_X_ROOT/check_input"
    ;;
  check)
    mkdir -p "$TOUCH_X_ROOT/logs"
    timeout -k 3s 310s "$TOUCH_X_ROOT/check_input" "${2:-30}" "${@:3}" 2>&1 \
      | tee "$TOUCH_X_ROOT/logs/input_$(date -u +%Y%m%dT%H%M%SZ).log"
    ;;
  *) echo 'Usage: bash touch_x/run.sh {setup|diagnostic|build|check [seconds] [--no-calibration]}' >&2; exit 2 ;;
esac
