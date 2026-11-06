# Quest 3 integration plan

Prepared 2026-10-22. Deferred by the user for later review. See the resume note below.

## Recommended architecture

Build a standalone Android ARM64 Unity app for Quest 3. Keep Gazebo, ROS controllers, MoveIt Servo and the bridge on the existing Ubuntu computer. Transfer robot state over a local network; static greenhouse and robot assets ship inside the app. The Gazebo GUI and Unity Editor are optional during normal headset use.

```text
Ubuntu: ROS commands → Gazebo → ROS TF → pose bridge
                                            │ Wi-Fi LAN
                                            ▼
Quest 3: pose receiver → robot visuals + tracked XR camera
                                            │ optional later
                                            ▼
                       command receiver on Ubuntu → existing gate/Servo
```

USB is for device authorization, APK installation, logs and profiling in this baseline. It is not a Quest Link display connection. Official Quest Link is Windows-only. Do not make an unofficial Linux PCVR stack a prerequisite.

## Existing foundation and gaps

- Unity 6000.0.66f2, built-in renderer, reusable greenhouse and TIAGo meshes.
- 37 TF frames (36 visual links plus base footprint), read-only UDP bridge and desktop robot-eye toggle.
- Base/arm live-follow and stale/recovery checks passed. The current TF root differs slightly from Gazebo physical ground truth: approximately 5 mm after the short drive test. Longer-run absolute accuracy remains unverified.
- Only Linux playback support is installed. Android SDK/NDK/OpenJDK and Android build support are missing from this Editor installation.
- Package manifest has no OpenXR, XR Plug-in Management, Input System or XR Interaction Toolkit.
- Receiver binds to loopback. The bridge can target a host IP, but its default is localhost. Current full snapshots are around 4 KB and can fragment over Wi-Fi.
- Runtime camera construction and DesktopPreviewCamera must be separated from the tracked XR camera. The desktop IMGUI panel is not a headset interaction UI.

## Phase 1: build foundation and hardware smoke test

Keep a reproducible desktop build alongside the Quest build. Start with the existing Editor; resolve a compatible set of OpenXR, XR Plug-in Management, Input System and XR Interaction Toolkit versions and commit the package lock. Add Meta OpenXR extensions only for features that require them. A Unity upgrade or render-pipeline migration is a separate decision if compatibility or device profiling demonstrates a need.

Install matching Android build support plus SDK/NDK/OpenJDK. Configure the Android profile (Unity 6.0 uses Android rather than the newer dedicated Quest profile), ARM64/IL2CPP, Internet permission, Quest OpenXR/controller profile and the SDK/API/graphics settings required by the resolved package validation. Use a test application identifier and development build.

Enable headset developer mode and authorize USB debugging. Build a small XR scene first, install via ADB, confirm stereo rendering, 6DoF tracking, controller detection and pause/resume. This separates toolchain problems from greenhouse performance problems.

Acceptance: installable APK launches on the physical Quest 3; tracking and controllers work. Desktop preview still builds. Package/Editor versions are recorded.

## Phase 2: greenhouse observation in VR

Separate shared scene/robot rendering from desktop input and camera creation. Provide an XR Origin with the headset camera and controller rays. Ensure only one camera rig is active. Keep the current built-in materials initially; measure them on the device before deciding on URP or asset conversion.

Offer two view modes:

1. Observer mode: a stationary viewpoint beside the robot, with recenter and optional teleport/snap turning. It is the initial default and remains independent of robot motion.
2. Robot-eye mode: a calibrated rig anchor at the robot camera position. Recenter maps the user's current physical head position to that anchor, avoiding a doubled standing-height offset. Preserve the headset's local head tracking. Base translation/yaw may move the anchor; do not force the tracked camera to inherit robot pitch/roll or head tilt on each packet. Headset movement does not command the robot head in the first release.

Desktop R continues to use DesktopPreviewCamera. XR uses its own view controller; that desktop component must never overwrite the headset camera transform. Replace the IMGUI controls with a world-space canvas reachable by controller rays: connection state, view mode, recenter, flower selection and exit to observer mode.

Acceptance: correct scale, floor height, forward/up directions and stereo; natural look-around in both modes; recenter works seated or standing; no duplicate cameras or camera snapping from desktop code. Local XR input simulation can test interactions but cannot replace the physical headset check.

## Phase 3: live Ubuntu-to-headset state

Add a configurable receiver bind address/port and a PC/headset pairing or endpoint configuration. Explicitly set the bridge's destination to the Quest LAN address. Check Wi-Fi client isolation, host firewall and permitted sender. Keep the existing local desktop defaults usable.

Version the network protocol. Add snapshot identifiers, frame completeness, sequence ordering and timing information. Split UDP snapshots into conservative datagram sizes (target <=1200 bytes), assemble bounded snapshots and discard incomplete, duplicate, late or older state. This removes reliance on fragmented 4 KB datagrams. Use a short pose interpolation buffer for the robot; render headset tracking at native XR cadence, independently of the 20 Hz robot stream. Do not interpolate the user's head through the network buffer.

Show connection loss visibly. Freeze the last robot state and mark it stale; clear alignment/contact indications, and allow returning to observer mode. Reconnect without restarting Gazebo. Android background/suspend/resume must reopen/recover networking cleanly. Use round-trip probes or clock-offset estimation before reporting network latency; timestamps alone across unsynchronized devices do not establish one-way latency.

Acceptance: a 10-minute device session follows base and arm movements; drop/reorder/reconnect tests do not rewind or explode the robot; headset removal, app suspension and Wi-Fi loss recover. Record packet freshness, gaps, pose error and rendering frame times. Recheck accumulated TF-versus-Gazebo offset after driving, rather than treating the desktop short-run result as a long-run guarantee.

## Phase 4: device performance and comfort

Profile on Quest 3 with the whole greenhouse. Start with a requested 72 Hz rendering target (13.9 ms frame budget) and verify actual supported/selected refresh rate. Measure CPU/GPU timing, draw calls, memory and thermal behavior. Reduce plant geometry/alpha overdraw, simplify shaders, add LODs, batch shared geometry, limit lights and use supported stereo/foveation options where profiling supports them. Change render pipelines only when the measured benefit justifies the asset conversion.

Test robot-eye movement in short sessions, with observer mode immediately available. Keep head tracking independent from network stalls. Use controller button bindings for view toggle/recenter and flower selection; keep free locomotion separate from robot driving.

Acceptance: sustained target refresh on the actual device for at least 10 minutes, stable tracking, acceptable visual quality and no repeated thermal/frame-time spikes. This cannot be signed off from the Editor simulator alone.

## Phase 5: optional controller teleoperation

Observation is the first deliverable; controller teleoperation is a separate milestone after the network and XR rig pass.

Map a thumbstick to bounded base commands with an explicit enable control. For the arm, use a held controller grip as a clutch: latch the controller/tool reference on grip, map relative motion into calibrated base-frame Cartesian velocities, and send through the existing `/strawberry/hand_twist`, `/strawberry/hand_clutch` gate and MoveIt Servo. Do not send absolute controller coordinates directly to robot joints. Give only one input source control at a time.

Commands require their own validated session/sequence/age checks and a receiver-side watchdog on Ubuntu. Release, lost tracking, headset removal, app pause or network loss must stop motion. Test release/timeout behavior and controller switching in simulation. No startup, reconnect or recenter operation may cause a movement command. Visual flower markers remain alignment aids, not contact sensing or haptic feedback.

Touch X can remain a later arm input adapter to the same gate. Optical hand tracking, passthrough, force feedback and real-robot deployment are separate scope decisions.

Acceptance: bounded commands, correct directions, release-to-stop and watchdog stop tested under disconnection and tracking loss; no jumps on clutch engagement or recentering.

## First deliverable and prerequisites

First deliverable: a sideloaded Quest 3 APK showing the greenhouse and live TIAGo, with observer/robot-eye modes, head tracking, recenter and connection status. Continue controlling TIAGo through the existing ROS/Gazebo controls for this milestone.

Required for device verification: a physical Quest 3, authorized developer-mode USB connection, and a LAN shared with Ubuntu. Hardware availability and network policy have not yet been checked. Device-only acceptance criteria remain pending until these are available.

## Official references

- Unity 6.0 Meta Quest workflow and OpenXR package options: https://docs.unity.com/en-us/engine/6000.0/manual/xr/configuring-project-for/meta-quest-develop
- Meta manual setup, Android support and Unity 6.0 build-target distinction: https://developers.meta.com/vr/documentation/unity/unity-tutorial-hello-world-manual-steps/
- Quest Link platform restriction: https://docs.unity.cn/Packages/com.unity.xr.meta-openxr@2.1/manual/get-started/link.html
- XR Device Simulator: https://docs.unity3d.com/Packages/com.unity.xr.interaction.toolkit@3.0/manual/xr-device-simulator-overview.html

## Resume note — deferred on 2026-10-22 at user request

The user requested: “we can do it later, put the plan in the memory to be reviewed later by me.” Do not resume Quest installation or implementation until the user requests it.

- No Quest headset is currently available for testing (confirmed by the user).
- Implementation had only just begun: added five XR/UI package entries to the manifest, then reverted all five when the user deferred. The existing package lock was unchanged; no XR rig, networking changes, Quest APK, or Android project settings were implemented.
- Android module installation was canceled during its initial download (about 3%). At cancellation only `LinuxStandaloneSupport` was installed; no Android playback engine was present. A partial installer download may remain in Unity's download cache. Installer log: `/tmp/strawberry-android-install.log` (temporary, may not persist).
- Candidate versions checked against official Unity registry metadata: OpenXR 1.15.1, XR Management 4.5.3, Input System 1.14.2, XR Interaction Toolkit 3.0.11, uGUI 2.0.0. These were not installed or compatibility-tested; review the version set when resuming.
- Unity’s existing `modules.json` listed a macOS `.pkg` URL for Android support despite this Linux host. Verify that the installer selects a Linux module before resuming; the attempted download was canceled before platform installation could be checked.
- Preserve the existing desktop greenhouse preview, R-key robot-eye camera and live Gazebo bridge. The proposed first Quest deliverable remains viewing only; controller teleoperation is a separate later milestone.
