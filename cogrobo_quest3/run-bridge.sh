#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")"
set +u
source /opt/ros/humble/setup.bash
source "$HOME/cogrobo_proj/strawberry_sim_ws/install/setup.bash"
set -u
exec python3 host/quest_bridge.py "$@"
