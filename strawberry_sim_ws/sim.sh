#!/usr/bin/env bash
# Start or check the greenhouse without inheriting another ROS workspace overlay.
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ! -f "$workspace/install/setup.bash" ]]; then
  echo "Build this workspace first: colcon build --base-paths src/strawberry_greenhouse_sim --symlink-install --packages-select strawberry_greenhouse_sim" >&2
  exit 1
fi

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
set +u
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
set -u

# A local copy of the newer library keeps this machine runnable until its apt upgrade.
if ldd /opt/ros/humble/lib/twist_mux/twist_mux | grep -q 'libdiagnostic_updater.so => not found'; then
  fallback="$workspace/run/deps/opt/ros/humble/lib"
  if [[ ! -f "$fallback/libdiagnostic_updater.so" ]]; then
    echo "Upgrade ROS first: sudo apt-get install -y --only-upgrade ros-humble-diagnostic-updater" >&2
    exit 1
  fi
  export LD_LIBRARY_PATH="$fallback:${LD_LIBRARY_PATH:-}"
fi

case "${1:-launch}" in
  launch)
    shift || true
    mkdir -p "$workspace/run"
    # Gazebo Classic reuses a live server; a second launch then fails to spawn TIAGo.
    if pgrep -u "$(id -u)" -x gzserver >/dev/null; then
      echo "A Gazebo server is already running. Stop the previous simulation before launching again." >&2
      pgrep -a -u "$(id -u)" -x gzserver >&2 || true
      exit 1
    fi
    if ! flock -n "$workspace/run/launch.lock" true; then
      echo "A greenhouse launch is already in progress." >&2
      exit 1
    fi
    exec flock -n -E 73 "$workspace/run/launch.lock" ros2 launch strawberry_greenhouse_sim strawberry_tiago.launch.py "$@"
    ;;
  check)
    shift || true
    exec ros2 run strawberry_greenhouse_sim verify_streams.py "$@"
    ;;
  reach)
    shift || true
    exec ros2 run strawberry_greenhouse_sim verify_reach.py "$@"
    ;;
  drive)
    exec ros2 run strawberry_greenhouse_sim drive.py
    ;;
  *)
    echo "Usage: ./sim.sh [launch [launch arguments] | check [--duration SECONDS] | reach [--execute] | drive]" >&2
    exit 2
    ;;
esac
