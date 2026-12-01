# Quest 3, Touch X and Assisted position plots

This directory contains the working integration previously installed separately
at `/home/nurchools/cogrobo_quest3`. The matching ROS controller, perception and PC
viewer changes are committed in `../strawberry_sim_ws`; a second overlay download
is not needed.

## Included functionality

- Manual, Assisted and Autonomous modes, flower selection, normal alignment and
  checked automatic approach planning.
- Quest 3 USB robot-eye video from the same renderer as the PC view, in all modes.
  In Manual, holding the right side grip maps headset yaw/pitch to the robot's own
  head joints.
- Touch X button-toggle activation in Assisted: automatic preparation, normal
  alignment, hemisphere entry, saved-position stylus centring, then tool
  translation while preserving the flower-normal orientation.
- A hemisphere whose diameter is twice the measured flower diameter. The device
  renders its curved wall and flower-plane boundary using the SDK continuous
  rating, capped at 1.75 N. Stylus centring retains its separate 0.8 N cap.
- Robot-view movement directions and 2:1 haptic-to-simulation travel: 2 mm on the
  device requests 1 mm in simulation. The requested fast profile retains the
  simulator's joint, collision and workspace checks.
- Independent X/Y/Z measured position plots against simulation time. Grey is
  waiting/planning/handover, blue automatic motion, and orange haptic control.
  Horizontal dashed lines show the commanded approach target's X, Y and Z.
  Each activation is a new recording; deactivation freezes and saves CSV/PNG/JSON.

The [operator guide](OPERATOR-GUIDE.txt) is the full operating reference. The
[technical reference](TECHNICAL-REFERENCE.txt) covers perception, locomotion,
planning, frames, force rendering and mode ownership. Older dated entries in
other notes describe previous profiles.

The [haptic motion and force calculation PDF](documents/Haptic_Motion_and_Force_Calculations.pdf)
explains the input mapping, hemisphere projection, speed response and force
rendering equations for the saved profile, with worked examples and source links.

## Prepare a checkout

The deployed layout uses two paths under the WSL user's home:

```text
~/cogrobo_proj/          this repository, containing strawberry_sim_ws/
~/cogrobo_quest3/        this integration directory, or a symlink to it
```

For a fresh checkout, clone as `~/cogrobo_proj`, then run:

```bash
cd ~/cogrobo_proj
python3 cogrobo_quest3/setup_workspace.py --link
```

The helper creates compatibility symlinks only when their names are unused. It
refuses to overwrite an existing checkout or integration directory. On the
original laptop, the separate working integration already exists and remains
usable; do not replace it merely to read this copy. Stop the simulation before
deliberately switching between installations. `--check` inspects the layout.

Use the [workspace install/build instructions](../strawberry_sim_ws/README.md)
for ROS 2 Humble, Gazebo Classic, MoveIt, TIAGo and the vision packages. The live
planner/plotter additionally need Ubuntu packages `python3-scipy`,
`python3-matplotlib` and `python3-tk`. The host bridge uses Python's TLS support
and the `openssl` command.

Install the Unity version in each project's `ProjectSettings/ProjectVersion.txt`
through Unity Hub. The PC viewer is built by `strawberry_sim_ws/sim.sh unity`.
The standalone Quest client is the separate `QuestClient/` Unity project; install
the matching Android Build Support, ARM64 IL2CPP, SDK/NDK and JDK. The included
`install-android-tools.py` is optional and requires explicit Android licence
acceptance before downloading tools.

### Touch X on Windows / WSL2

Install the manufacturer's Touch X driver and OpenHaptics runtime separately,
configure and calibrate the device, then close Smart Setup before opening the
adapter. The proprietary SDK/DLLs are not redistributed here.

Build or update the native adapter with PowerShell:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\haptic\Install-Windows.ps1
```

Run that command from this integration directory with the Touch X controller
stopped. It compiles the supplied C# source, runs force-model self-tests and
installs the executable under `%LOCALAPPDATA%\CogroboTouchX`. The controller
queries the connected device's continuous force capability before enabling
the wall profile. Force-model tests alone do not initialize the physical device.

### Quest client and USB tools

Install Android platform-tools for Windows. The current laptop uses
`%LOCALAPPDATA%\CogroboQuest\platform-tools\adb.exe`. Enable Quest developer mode,
connect a data-capable USB cable and accept USB debugging in the headset.

Build the Quest APK from WSL using the installed editor, for example:

```bash
mkdir -p ~/cogrobo_quest3/logs
~/Unity/Hub/Editor/6000.0.66f2/Editor/Unity \
  -batchmode -quit -buildTarget Android \
  -projectPath "$HOME/cogrobo_quest3/QuestClient" \
  -executeMethod QuestClientBuild.BuildAndroid \
  -logFile "$HOME/cogrobo_quest3/logs/quest-client-build.log"
```

Install `QuestClient/Builds/QuestRobotEye.apk` using Windows ADB. When calling
Windows ADB from WSL, convert the APK filename with `wslpath -w`. Pairing keys,
TLS certificates and tokens are generated locally by the host bridge and copied
to the headset by the launcher; they are not in Git.

The checked-in launchers reproduce the tested laptop configuration: WSL distro
`Ubuntu-22.04`, Linux user `nurchools`, Windows profile `hp`, and the Quest serial
in `quest-control.py`. On another machine, update the four `.cmd` paths,
`quest-control.py`'s `ADB`/`SERIAL`, and `haptic-control.py`'s `WINDOWS` path to
match the local profile/device. The PowerShell installers themselves use
`%LOCALAPPDATA%` automatically. Install the OpenHaptics DLLs where the native
controller's SDK search can find them; see the technical reference.

## Operate

Double-click `Start Touch X Assisted.cmd` in Windows File Explorer to open the
simulation, PC viewer, plotting monitor and native haptic adapter. Choose
Assisted with **M**, select a flower with **Tab**, leave PC keyboard/mouse
robot controls off when using Touch X, and press the primary stylus button once.
Wait for automatic preparation and centring, then move the stylus. Press again
to deactivate and save/freeze the position plots.

With Quest, run `Start Cogrobo Quest.cmd` **first**, then start Touch X. Press
**R** in the PC viewer to compare its robot-eye view. Quest video remains live
in all modes; head-joint control uses the right grip in Manual.

`Stop Touch X Assisted.cmd` releases the haptic device. To close the complete
managed session from WSL, run:

```bash
cd ~/cogrobo_quest3
python3 haptic-control.py stop
python3 quest-control.py stop
```

The second command also closes the computer session when the headset is
disconnected. Plot CSV/PNG/JSON files are saved under
`recordings/assisted-positions/` when leaving a run or stopping the simulation.

## Software checks

```bash
source /opt/ros/humble/setup.bash
source ~/cogrobo_proj/strawberry_sim_ws/install/setup.bash
cd ~/cogrobo_quest3
ROS_DOMAIN_ID=122 python3 -m pytest -q tests
ROS_DOMAIN_ID=123 python3 tests/check_assisted_position_ros.py
```

The latter uses isolated synthetic ROS telemetry, not the device. The live
checks under `tests/check_*` require their documented simulator/device setup;
they should not be mixed into an operator session. `haptic/Check-Offline.ps1`
compiles and exercises the force model without enabling forces.

The [1 December 2026 hardware validation](VALIDATION-2026-12-01.json) records
live Quest video confirmed in all three modes and real robot-head movement
verified again after a full restart. If video is live but head control reports
tracking unavailable, keep the headset worn and awake, restart the Quest
viewer, then release and hold the right side grip again in Manual.
Run timed mode-cycling checks separately from an operator approach: a mode
change interrupts the current arm action. Touch X was not retested in that
session; its saved profile and runtime source are unchanged.

Unity `Assets`, `Packages`, settings, build/check scripts, ROS source, native
adapter source, diagnostics and guides are included. Regenerate Unity builds,
APKs, ROS build/install directories and platform dependencies locally. Runtime
logs, recordings, pairing credentials, caches and old controller backups are
intentionally outside the source snapshot.
