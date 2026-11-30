#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/.."
set +u
source /opt/ros/humble/setup.bash
set -u
exec python3 telemetry/assisted_positions.py "$@"
