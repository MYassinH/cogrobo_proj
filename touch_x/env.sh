#!/usr/bin/env bash
TOUCH_X_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export GTDD_HOME="$TOUCH_X_ROOT/state"
export OH_SDK_BASE="$TOUCH_X_ROOT/vendor/openhaptics_3.4-0-developer-edition-amd64/opt/OpenHaptics/Developer/3.4-0"
export LD_LIBRARY_PATH="$TOUCH_X_ROOT/vendor/TouchDriver2022_04_04/usr/lib:$TOUCH_X_ROOT/vendor/openhaptics_3.4-0-developer-edition-amd64/usr/lib:$TOUCH_X_ROOT/runtime/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PATH="$TOUCH_X_ROOT/vendor/TouchDriver2022_04_04/bin:$PATH"
