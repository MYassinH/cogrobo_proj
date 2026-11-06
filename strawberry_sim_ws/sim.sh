#!/usr/bin/env bash
# Start or check the greenhouse without inheriting another ROS workspace overlay.
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-launch}" != build && ! -f "$workspace/install/setup.bash" ]]; then
  echo "Build this workspace first: colcon build --base-paths src --symlink-install --packages-select strawberry_vision_msgs strawberry_flower_vision strawberry_greenhouse_sim" >&2
  exit 1
fi

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
set +u
source /opt/ros/humble/setup.bash
if [[ -f "$workspace/install/setup.bash" ]]; then
  source "$workspace/install/setup.bash"
fi
set -u
mkdir -p "$workspace/run/ros_logs"
export ROS_LOG_DIR="$workspace/run/ros_logs"

# A local copy of the newer library keeps this machine runnable until its apt upgrade.
if [[ "${1:-launch}" != build && "${1:-launch}" != test ]] && ldd /opt/ros/humble/lib/twist_mux/twist_mux | grep -q 'libdiagnostic_updater.so => not found'; then
  fallback="$workspace/run/deps/opt/ros/humble/lib"
  if [[ ! -f "$fallback/libdiagnostic_updater.so" ]]; then
    echo "Upgrade ROS first: sudo apt-get install -y --only-upgrade ros-humble-diagnostic-updater" >&2
    exit 1
  fi
  export LD_LIBRARY_PATH="$fallback:${LD_LIBRARY_PATH:-}"
fi

case "${1:-launch}" in
  build)
    shift
    cd "$workspace"
    exec colcon build --base-paths src --symlink-install --packages-select strawberry_vision_msgs strawberry_flower_vision strawberry_greenhouse_sim "$@"
    ;;
  test)
    shift
    cd "$workspace"
    exec colcon test --base-paths src --packages-select strawberry_vision_msgs strawberry_flower_vision strawberry_greenhouse_sim --python-testing pytest --return-code-on-test-failure "$@"
    ;;
  test-live)
    shift
    exec python3 "$workspace/scripts/test_staged_flower_motion.py" "$@"
    ;;
  test-assisted)
    exec python3 "$workspace/scripts/test_assisted_flower_control.py"
    ;;
  gazebo|unity)
    exec python3 "$workspace/scripts/preview_launcher.py" "$@"
    ;;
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
    exec flock --no-fork -n -E 73 "$workspace/run/launch.lock" ros2 launch strawberry_greenhouse_sim strawberry_tiago.launch.py "$@"
    ;;
  gui)
    # Attach a graphical client to the existing headless simulation.
    if ! pgrep -u "$(id -u)" -x gzserver >/dev/null; then
      echo "No Gazebo server is running. Start ./sim.sh launch first." >&2
      exit 1
    fi
    if pgrep -u "$(id -u)" -x gzclient >/dev/null; then
      echo "A Gazebo window is already running. Switch to it with Alt+Tab."
      exit 0
    fi
    export GAZEBO_PLUGIN_PATH="$workspace/install/strawberry_greenhouse_sim/lib:${GAZEBO_PLUGIN_PATH:-}"
    # model:// ROS package meshes require the package's parent share directory.
    export GAZEBO_MODEL_PATH="$workspace/install/strawberry_greenhouse_sim/share/strawberry_greenhouse_sim/models:/opt/ros/humble/share:${GAZEBO_MODEL_PATH:-}"
    export GAZEBO_MODEL_DATABASE_URI=""
    shift
    exec gzclient "$@"
    ;;
  check)
    shift || true
    exec ros2 run strawberry_greenhouse_sim verify_streams.py "$@"
    ;;
  reach)
    shift || true
    exec ros2 run strawberry_greenhouse_sim verify_reach.py "$@"
    ;;
  vision-check)
    shift || true
    exec python3 "$workspace/scripts/check_flower_vision.py" "$@"
    ;;
  drive)
    exec ros2 run strawberry_greenhouse_sim drive.py
    ;;
  vr-bridge)
    shift || true
    exec ros2 run strawberry_greenhouse_sim vr_state_bridge.py "$@" --ros-args -p use_sim_time:=true
    ;;
  *)
    echo "Usage: ./sim.sh [build | test | test-live | test-assisted | gazebo [--headless] | unity | launch [launch arguments] | gui | check [--duration SECONDS] | vision-check [test options] | reach [--execute] | drive | vr-bridge [--demo]]" >&2
    exit 2
    ;;
esac
