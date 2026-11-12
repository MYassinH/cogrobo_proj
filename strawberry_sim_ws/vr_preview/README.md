# Strawberry greenhouse desktop VR preview

This Unity scene mirrors the Gazebo greenhouse and TIAGo poses on a normal monitor. Gazebo remains responsible for robot physics, ROS controllers and sensors. Unity renders the visual meshes and colors from the running TIAGo URDF. In Manual mode, target markers start hidden; press **T** to show them. Assisted and Autonomous modes automatically show guidance overlays. The selected marker turns green when the tool and target are within 3 cm. That marker is visual feedback only, not pollination or contact physics.

## Two-command startup

From `/home/myassin/cogrobo_proj/strawberry_sim_ws`, in separate terminals:

```bash
./sim.sh gazebo --headless
./sim.sh unity
```

`gazebo --headless` starts the simulator, ROS controllers and combined pose/control bridge with no Gazebo window. Use `./sim.sh gazebo` instead to include its graphical window. An already running greenhouse/bridge is reused; an existing Gazebo window is not forcibly closed by `--headless`. When starting fresh, leave the simulation terminal open; Ctrl+C stops its launch and bridge.

`unity` builds the standalone Linux viewer if source assets/settings changed, then opens it. Subsequent starts reuse that build. It reuses an open viewer and stops Editor Play mode before opening a player so only one receiver owns the pose port. The first build can take several minutes. For editing rather than everyday robot control, `./sim.sh unity --editor` opens the project and starts its scene in Play mode.

In the standalone viewer:

| Control | Action |
| --- | --- |
| M or mode button | Cycle Manual → Assisted → Autonomous; switching stops old input |
| C or Enable robot controls button | Enable/disable Manual or Assisted input |
| Hold left mouse + drag (Assisted) | Move across the plane perpendicular to the locked flower normal |
| Z / X (Assisted) | Advance / retreat along the flower normal; increasing inward resistance near the flower |
| B (Assisted) | Toggle normal alignment with continuous shoulder/elbow/wrist posture optimisation |
| Assisted connector colour | Red outside 25 mm; blue at/inside 25 mm. Outward gain is 0.8 at 30 mm and 0.5 at 35 mm; green remains the flower-normal line |
| Start autonomous approach button | Explicitly start the selected autonomous approach |
| Arrow keys | Drive base (0.08 m/s, 0.30 rad/s) |
| I/K, J/L, U/O | Tool translation along base X/Y/Z (default 0.06 m/s) |
| Shift + same key pairs | Tool roll/pitch/yaw (default approximately 0.25 rad/s) |
| Space | Stop and disable robot input |
| R or Robot eye view button | Toggle head-camera view / restore free camera |
| WASD, Q/E, right-drag | Free viewing camera only |

No G/clutch key is needed in the Unity viewer; the bridge supplies the arm clutch while tool movement is commanded. The tool-speed slider adjusts translation from 0.01 to 0.15 m/s and rotation from 0.05 to 0.60 rad/s. Release keys to stop the corresponding movement. Switching away from the viewer disables Unity control; enable it again with C on return. Closing/suspending the viewer or losing the stream also stops input. A separate wall-clock watchdog on Ubuntu stops output if no valid Unity heartbeat arrives for 0.20 s. Commands use localhost UDP 15044; state uses 15045. The arm retains the existing clutch gate, limits and Servo. The first release is for the simulated TIAGo; it adds no flower contact dynamics.

The path is Unity input → local bridge → ROS base controller / arm gate and MoveIt Servo → Gazebo physics → ROS TF → Unity visuals. The receiver is loopback-only. Do not enable a second operator/input source at the same time. Logs are in `run/preview-bridge.log`, `run/unity-editor.log` and `run/unity-player.log` (an existing Editor may keep its original log location).

The instructions below describe the separate low-level commands for debugging and editing; they are not required for two-command startup.

## Open on this Ubuntu computer

Unity Editor `6000.0.66f2` is installed on this computer. Open the existing preview project with:

```bash
~/.local/bin/unity open /home/myassin/cogrobo_proj/strawberry_sim_ws/vr_preview
```

The project uses the built-in rendering pipeline and has no external Unity packages for the desktop preview. The first import may take several minutes because of the strawberry Collada mesh.

Open `Assets/Scenes/GreenhousePreview.unity` and press **Play**. If the scene needs to be regenerated, choose **Strawberry → Build desktop preview scene**. Use right-mouse drag to look around, WASD to move, Q/E for height, Tab to cycle flowers, T to toggle target markers, and left-click a visible marker to select it. In integrated vision mode the selected target is confirmed by ROS; clicking a detected marker or pressing Tab requests its tracking ID. The Auto select flower button returns to automatic selection. The initial static target in legacy/demo mode is `flower_left_01_1`. Press **R** or click **Robot eye view [R]** to lock the view to TIAGo’s head camera. It follows the base and head continuously; press R again (or **Free camera [R]**) to restore your previous free-camera position and direction. Click inside the Game view before using keyboard controls. WASD and mouse-look are disabled while following the head. The view freezes and shows “stale” if poses stop arriving; you can still return to the free camera. This is Unity rendering from the URDF camera mounting pose, not the Gazebo RGB image stream.

For a synthetic data check before Gazebo is running, in another terminal from the workspace root:

```bash
./sim.sh vr-bridge --demo
```

For live TIAGo motion, launch Gazebo in one terminal:

```bash
./sim.sh launch gzclient:=False
```

Run the bridge in a second terminal:

```bash
./sim.sh vr-bridge
```

In integrated vision mode, the bridge sends `gazebo_world`-frame TIAGo link transforms, detected flowers, actual observation freshness, stand-off points and the confirmed ROS target at 20 Hz via UDP to `127.0.0.1:15045`; the live bridge also accepts explicitly enabled Unity robot commands on localhost port 15044; the demo mode never accepts robot commands. Unity displays **LIVE Gazebo pose stream** when it receives both the base and tool transforms. The bridge refuses a second local sender to the same destination IP/port, including live/demo conflicts. Stop the existing bridge with Ctrl+C before switching modes. If Gazebo is restarted, restart the bridge too so it cannot retain TF history from the previous simulation. Unity prioritizes live packets if both arrive. Stop the bridge with Ctrl+C. If the stream stops for 0.5 seconds, Unity labels the pose stale and clears the flower alignment indication.

## Robot control and required processes

Unity receives poses and can optionally send local keyboard robot commands after C enables them. **WASD in Unity moves the viewing camera; arrows drive TIAGo when controls are enabled.** The combined bridge routes commands to existing ROS controllers and the arm gate/Servo; Gazebo continues to own physics.

For live motion, keep the Gazebo server and its ROS launch, the live bridge, and Unity Play mode (or a standalone player) running. The Gazebo graphical window is optional: `./sim.sh launch gzclient:=False` runs the simulator without it. To drive while watching Unity in that setup, run `./sim.sh drive` in a terminal: arrows/WASD drive the base, Space stops, Q exits. Keep that terminal focused to send its keys. No Gazebo window is needed for this terminal control.

To open Gazebo’s graphical window while a headless simulation is already running, use `./sim.sh gui` in another terminal. This attaches to the existing server with the robot mesh and control-panel paths configured. For a fresh simulation with graphical base and arm controls, start with `./sim.sh launch` and focus Gazebo. Arrows/WASD drive the base. Hold Ctrl with I/K, J/L, U/O for tool translation along base X, Y, Z; add Shift for roll, pitch, yaw. Release the keys to stop. See the root README for Servo readiness and speed sliders. Unity follows those movements automatically. Only one control input source should be active at a time.

The Unity camera and Gazebo camera are independent, so their viewpoints need not match. Static greenhouse geometry is exported, not streamed; rerun the exporters after changing the world or robot configuration. The preview is a visual pose mirror and does not add flower contact or pollination physics.

With the default graphical launch, closing Gazebo's window also shuts down its server and ROS launch. Closing Unity does not stop Gazebo. Stopping the bridge leaves the last robot pose in Unity and shows a waiting/stale indication; restart the live bridge to reconnect.

The [synchronization test report](../docs/UNITY_SYNC_TEST.md) records the live motion and recovery checks. The bridge follows ROS TF; an independent check found about 5 mm of base offset from Gazebo ground truth after a short drive, so absolute alignment can drift with odometry.

## Shared geometry and coordinates

The file `Assets/Resources/greenhouse_scene.json` is exported from Gazebo's `strawberry_greenhouse.world` and `flower_ground_truth.csv`. Re-export after regenerating the world:

```bash
python3 src/strawberry_greenhouse_sim/scripts/generate_world.py
python3 vr_preview/export_scene.py
```

Gazebo uses X forward, Y left, Z up. Unity uses Z forward, X right, Y up. The preview applies the mapping `(x, y, z)_Unity = (-y, z, x)_Gazebo` to the greenhouse and every streamed robot pose. The strawberry mesh and textures are copied from the existing Apache-2.0 [Plant2SimDynamics adaptation](../src/strawberry_greenhouse_sim/models/textured_strawberry_trial/ATTRIBUTION.md); the wood, soil and gravel textures are copied from the existing [CC0 sources](../src/strawberry_greenhouse_sim/models/greenhouse_materials/ATTRIBUTION.md).

The TIAGo visual meshes were exported from the active `robot_description` into `Assets/Resources/Robot/` by `python3 vr_preview/export_robot.py`. That script also writes `Assets/Resources/tiago_visuals.json` and the bridge's frame list. If the robot configuration changes, first save `/robot_state_publisher`'s `robot_description` parameter to `vr_preview/robot_description.urdf`, rerun the exporter, and rebuild the ROS package.

On first import, press T and check that the flower markers land on the rendered blossoms. The target coordinates are approximate surface points measured from the plant mesh, around 1 cm from the center of the two white flower meshes. The CSV marker is the robot target; do not change it without checking the arm reach and contact position. If keyboard controls do not respond, set **Project Settings → Player → Active Input Handling** to **Both** and restart the Editor.

## Quest stage

This first project is a monitor preview. Once its geometry and live pose alignment are checked in the Unity Editor, add OpenXR, a Quest XR Origin, and Unity's XR Device Simulator. Replace the desktop camera with the XR camera while keeping the ROS scene and robot bridge. Profile the headset build before increasing plant detail or adding more lights. The Meta XR Simulator is not currently documented for Linux hosts, so use the Unity XR Device Simulator for monitor input here and a physical Quest for device testing.

## Live vision integration

The default main launch starts vision and localization. Live marker IDs (`track_1`, etc.) are ROS tracking IDs, distinct from named CSV ground truth. T shows detections; click or Tab requests selection, and the highlight follows ROS confirmation. The Auto select flower button requests ID -1. Grey tracks are stale; a fresh selected track has a cyan stand-off marker and normal line. Ground truth overlay separately displays the existing approximate CSV markers. Selecting a flower disables Unity manual input for that selection packet and does not enable arm approach. Use the explicit ROS service in the workspace README for approach control.

Robot and perception poses share `gazebo_world` so they remain aligned after odometry drift. Stand-off defaults to 0.15 m. Old/demo streams retain static local selection and world-frame robot poses. Source changes automatically trigger the standalone viewer rebuild on the next `./sim.sh unity`.

Automated rendering-state checks can be run with the installed Unity Editor:

```bash
~/Unity/Hub/Editor/6000.0.66f2/Editor/Unity -batchmode -nographics \
  -projectPath "$PWD/vr_preview" -executeMethod VisionIntegrationChecks.Run \
  -logFile "$PWD/run/unity-vision-checks.log"
```

Run this from `strawberry_sim_ws` with the Editor closed. It uses an empty unsaved scene and exits after testing coordinates, confirmed selection, ground truth visibility, stand-off, stale state and expired-track cleanup. It opens no robot sockets.

## Staged approach guidance

Selected-vision mode now locks the chosen centre/normal in `gazebo_world`. Blue connects the current `flower_contact_tip` to the 15 cm stand-off; green is the fixed normal segment to the flower. The active segment is highlighted. During final approach the live line connects the contact tip to the flower. Camera occlusion does not move/hide the locked goal.

The panel reports positioning, alignment, inward approach, reached or the blocking reason. Automatic motion must be enabled using the ROS service. Space and the Stop approach button cancel it and restore manual control after trajectory cancellation. Manual Unity drive/arm input is blocked while the trajectory owns the arm.

The controller uses the robot model's contact tip, not a physical pollination tool tip; see [the staged motion report](../docs/STAGED_FLOWER_APPROACH.md).

Plant mesh alignment is checked against the original Gazebo DAE for all 16 plants. A local +90° Unity Y rotation corrects the COLLADA import basis. The optional tool ball and guidance connector share `flower_contact_tip`, measured at the finger fronts rather than the wrist or internal grasp origin. The cyan ball is the 15 cm stand-off, while the selected flower ball is the perception contact center.

Full mode behavior, software resistance, stop rules and repeatable checks are documented in [Assisted control](../docs/ASSISTED_CONTROL.md).
