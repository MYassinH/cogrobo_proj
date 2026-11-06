# Unity preview handoff — 2026-10-22

## Goal

Make the Unity monitor preview match the Gazebo greenhouse and TIAGo more closely before adding VR. Gazebo remains the source of robot motion and physics; Unity renders the streamed poses.

## Completed

- Replaced the capsule and sphere robot proxy with visual meshes exported from the running TIAGo `robot_description`. The export script is `vr_preview/export_robot.py`; its URDF snapshot is `vr_preview/robot_description.urdf`. Unity loads 36 visuals from `vr_preview/Assets/Resources/tiago_visuals.json` and 22 OBJ meshes in `vr_preview/Assets/Resources/Robot/`.
- The ROS bridge now sends all 37 required visual link frames, using `src/strawberry_greenhouse_sim/config/vr_visual_frames.json`. The demo uses a saved 37-frame pose in `vr_demo_pose.json` and only shifts the whole robot slightly. Live packets take priority over demo packets.
- Hid the large colored flower target spheres by default. Press `T` in the preview to show small target markers. The strawberry Collada asset and textures come from the existing Gazebo model; its flowers are small white mesh details. The CSV flower targets are approximate surface points and were left unchanged.
- Updated `vr_preview/README.md` and `vr_preview/ASSET_ATTRIBUTION.md`.

## Verification done

- `colcon build` succeeded after the bridge/config changes.
- A live bridge test received all 37 frames. A standalone Unity player built from a temporary copy rendered a recognizable TIAGo with the large target markers hidden and displayed a live Gazebo pose stream. The screenshot is `/tmp/strawberry-player.png`; its player log had no runtime errors.
- The main `vr_preview` project imported in Unity batch mode and rebuilt its scene without C# compile errors. Python compilation and manifest checks passed. The demo packet contains 37 frames and is about 4.2 KB.

## Next when resuming

1. Check whether the Unity Editor opened after the last `unity open` command; its final state was not verified because work was stopped. Open `vr_preview/Assets/Scenes/GreenhousePreview.unity` and press Play.
2. Check the main Editor preview with the live Gazebo bridge and compare the robot and white flower mesh details with Gazebo. Fix any specific mismatch seen there. Do not run `vr-bridge --demo` and `vr-bridge` together for this check.
3. If Gazebo is stopped, start `./sim.sh launch gzclient:=False` in one terminal and `./sim.sh vr-bridge` in another. The preview instructions and controls are in `vr_preview/README.md`.

No current Gazebo or bridge process was seen at the last process check. That state may have changed.

## Resume check — 2026-10-22, 19:04 Dubai

- The earlier Editor had exited cleanly; reopened the main `vr_preview` project and entered Play mode.
- Reused the existing Gazebo server and started one live bridge, without a demo bridge. A UDP sample contained all 37 frames with `demo: false`.
- The main Editor Game view displays **LIVE Gazebo pose stream** and renders the complete TIAGo mesh, textured plants, beds and greenhouse. Large flower target markers remain hidden. Moved the runtime camera back for a whole-robot overview; this is not a saved camera change.
- Editor log: `/tmp/strawberry-unity-resume.log`; bridge log: `run/vr-bridge-resume.log`; screenshot: `/tmp/unity-live-overview.png`. No C# or runtime exceptions found in the resume log.
- Unity Play mode and the live bridge were left running. Robot/flower close-up comparison against Gazebo and motion synchronization under commanded movement remain to be checked; this resume verified live reception and the main Editor render only.

## Motion synchronization test — 2026-10-22

Completed short base forward/reverse and arm up/down tests in the main Editor, with headless Gazebo. All 36 rendered visual-link transforms tracked ROS TF (13,932 comparisons; maximum position difference 1.423 mm). Bridge interruption/recovery passed. Found approximately 4.84 mm of TF-to-Gazebo ground-truth base offset after driving; the current odometry-based root is not exact physical ground truth. See `docs/UNITY_SYNC_TEST.md` for measurements, operation and limitations. Updated both READMEs with the current state and control instructions. Removed the temporary Editor recorder after testing.

## Gazebo GUI attachment — 2026-10-22

Attached a separate `gzclient` to the existing headless server. The first client omitted `/opt/ros/humble/share` from `GAZEBO_MODEL_PATH`, so `model://pmb2_description/...` and other robot meshes were missing; this made the robot look incomplete. Restarted only the client with the correct path and verified TIAGo visual meshes in the GUI. Physics server PID remained 15973. Added `./sim.sh gui` with server/client checks and mesh/plugin paths; shell syntax and duplicate-client guard passed. Unity remains live. Corrected client log: `run/gzclient-assets.log`.

## Robot-eye view toggle — 2026-10-22

Added R and a HUD button to toggle a camera locked to the live head pose, with restoration of the previous free-camera pose. Camera extrinsics are exported from the fixed URDF chain from `head_2_link` to `head_front_camera_color_optical_frame` into `tiago_visuals.json`; no extra streamed frames or robot commands are needed. Stale poses freeze the view and prevent entering follow mode without fresh data. The button was checked in the live Editor; functional checks passed for enter/follow translation and rotation/restore/stale guards. Python export/manifest checks passed and Unity compiled without C# errors in `/tmp/strawberry-unity-pov.log`. Removed the temporary functional-check script. Screenshot: `/tmp/unity-robot-pov-button.png`; check result: `run/unity-pov-check.txt`.

## Latest user decision — Quest deferred, 2026-10-22

User asked to do Quest integration later and retain the plan for personal review. Full plan and exact resume state: `docs/QUEST3_INTEGRATION_PLAN.md`. No headset is currently available. Initial XR manifest additions were reverted; the Android download was canceled before module installation. Keep the desktop preview and robot-eye toggle. Wait for an explicit user request before resuming Quest work.

## Duplicate live-stream fix — 2026-10-22

User reported Unity looking as if two sources were updating it. Confirmed two live bridge processes targeting 127.0.0.1:15045: an old bridge from this chat (PID 26783) and a newer user-started bridge (PID 39835). The old bridge logged TF_OLD_DATA after Gazebo restarted, so alternating old/current TF was a likely cause of visible pose jumps. Stopped the old bridge, then restarted the remaining stream with a new single-source guard.

`vr_state_bridge.py` now takes a per-user, resolved-destination-IP/port advisory lock for the process lifetime. It covers direct `ros2 run`, `sim.sh`, and demo/live conflicts; aliases such as localhost and 127.0.0.1 resolve to the same lock. Separate destinations remain supported. Duplicate attempts fail with an explicit PID/message. Checks passed for duplicate/alias rejection, live-versus-demo rejection, and restart after exit; helper: `run/test_bridge_exclusivity.py`. Current stream log: `run/vr-bridge-single-source.log`. Restart the bridge after restarting Gazebo, since old TF history can persist across simulation-clock resets. Quest integration remains deferred.

## Two-command workflow and direct Unity controls — 2026-10-22

Current everyday commands (separate terminals, workspace root): `./sim.sh gazebo --headless` and `./sim.sh unity`. Omit `--headless` for Gazebo's graphical window. The Gazebo command starts/reuses one simulator and bridge; a fresh launch includes the bridge in ROS launch lifecycle. The Unity command now builds/reuses a **standalone Linux viewer**, avoiding Editor shortcut conflicts; `--editor` remains available for editing. It stops an Editor Play receiver before opening a player. First build takes a few minutes; subsequent starts reuse it until source/assets/settings change.

Added local Unity-to-ROS input on UDP 15044 in the existing bridge (state remains 15045). Press C or click Enable to arm input, arrows drive, I/K J/L U/O translate the tool; add Shift to rotate. User explicitly requested removing G: no G is required now. Default translation speed is 0.06 m/s (previously 0.025); rotation is approximately 0.25 rad/s. HUD slider adjusts translation 0.01–0.15 m/s and rotation 0.05–0.60 rad/s. R still toggles robot eyes. Space/C/focus loss/closing viewer disables input; a 0.20 s wall-clock receiver watchdog stops missing input. HUD keyboard focus is cleared so Space cannot re-activate a focused control button.

Control path: Unity → command receiver → `/key_vel` for base or `/strawberry/hand_twist` + `/strawberry/hand_clutch` → existing gate/MoveIt Servo → Gazebo. No headset/XR work is resumed. Tests passed in ROS_DOMAIN_ID=91 for bounded commands, invalid/replayed/competing inputs, release and timeout; duplicate bridge guard tests also passed. A direct live arm-path check produced 16 upward and 17 rotation hand inputs, 26 nonzero gated commands, 60 controller trajectories, 0.01746 rad maximum arm-joint change, Servo status 0, final clutch false. The user confirmed G-based input worked before requesting its removal. See `run/unity-arm-path-check.json`.

Logs: `run/preview-bridge.log`, `run/unity-editor.log`, `run/unity-player.log`. Built viewer: `run/unity-player/StrawberryPreview.x86_64`. Implementation: `scripts/preview_launcher.py`, `vr_preview/Assets/Scripts/RobotDesktopControl.cs`, `vr_preview/Assets/Editor/StartLivePreview.cs`. Quest plan remains deferred.

User confirmation after the no-G/speed-slider update: “it works fine.” Standalone rebuild succeeded and the viewer was reopened. The automated X11 key-injection checks did not reliably capture nonzero inputs, so do not treat their zero-message results as successful keyboard-motion validation; the direct ROS arm-path test and the user's interactive confirmation are the evidence. No further input changes requested.
