# Strawberry greenhouse simulation

This ROS 2 Humble workspace starts a TIAGo mobile manipulator in a Gazebo Classic 11 strawberry greenhouse on Ubuntu 22.04. The scene has two continuous timber planters, a sand-colored drivable floor, framed walls and a pitched roof, and 16 textured strawberry plants with two open blossoms each. The mesh has no buds, so the current world has 32 open flowers and no buds.

The flower positions and stages are recorded in [`flower_ground_truth.csv`](src/strawberry_greenhouse_sim/worlds/flower_ground_truth.csv) in the Gazebo world frame. The two mesh-local flower points were measured from the first plant with the RGB-D camera, then transformed to the other plants; they are approximate until the mesh is annotated directly. The `open` labels are visual annotations, not a biological pollination model. The default start puts TIAGo at world pose `(0.10, 0.75, 90°)` facing the left bed, near `flower_left_01_1` at approximately `(0.139, 1.379, 0.688)` m. The head tilts down to show the plant.

## Desktop VR preview

From this workspace, use two commands in separate terminals:

```bash
./sim.sh gazebo --headless
./sim.sh unity
```

The first starts Gazebo physics, ROS controllers, and a single live state/control bridge without a Gazebo window. Omit `--headless` to open Gazebo too. The second builds the standalone Unity viewer when needed and opens it; no Editor Play button or separate bridge command is needed. Existing matching processes are reused. Leave the simulation terminal running; Ctrl+C stops a newly started simulation and its bridge.

Press **M** or use the mode button to cycle **Manual → Assisted → Autonomous**. In Assisted mode, select a flower, enable controls with **C**, then hold left mouse and drag across its normal plane; **Z** advances and **X** retreats. Press **B** to toggle persistent normal alignment. Sideways motion away from the normal line and inward motion near the flower receive independent resistance; Z/X are never gated by centring or alignment. The fingertip connector is red outside the 15 mm lateral tolerance and blue inside it; green shows the normal to the flower centre. Autonomous mode has an explicit **Start autonomous approach** button. See [assisted controls and validation](docs/ASSISTED_CONTROL.md).

In Manual mode, click the Unity viewer and press **C** to enable robot controls. **Arrows** drive the base. Use **I/K**, **J/L**, **U/O** for tool forward/back, left/right, up/down; add **Shift** for rotation. The **Tool speed** slider adjusts translation from 0.01 to 0.15 m/s and rotation from 0.05 to 0.60 rad/s. **Space**, C, switching away, or closing the viewer stops Unity control. The ROS receiver stops commands after 0.20 s without a heartbeat. Arm input still passes through the existing clutch gate and MoveIt Servo. The arm only moves once Servo is ready.

**R** toggles the robot-eye view. WASD/Q/E and right-drag move the free camera; they do not drive the robot. The standalone viewer has no Unity Editor keyboard shortcuts. For source editing only, use `./sim.sh unity --editor` instead.

See [`vr_preview/README.md`](vr_preview/README.md) for desktop controls. The current
[Quest 3 / Touch X integration](../cogrobo_quest3/README.md) adds USB robot-eye video,
head control, haptic Assisted movement and XYZ position plots. Its operator guide
describes the current Touch X speed, mapping and hemisphere settings; the basic
keyboard controls below retain their separate limits. The earlier
[`Quest integration plan`](docs/QUEST3_INTEGRATION_PLAN.md) is historical design context.

## Install and build

Use an Ubuntu 22.04 amd64 desktop with a graphical display. First install [ROS 2 Humble for Ubuntu](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst), including `ros-humble-desktop`. The repository is private, so accept the GitHub collaborator invitation and [configure SSH access](https://docs.github.com/en/authentication/connecting-to-github-with-ssh) before cloning it:

```bash
git clone git@github.com:MYassinH/cogrobo_proj.git
cd cogrobo_proj/strawberry_sim_ws
```

Install the simulator, TIAGo packages, and build tools:

```bash
sudo apt-get update
sudo apt-get install -y ros-humble-tiago-gazebo ros-humble-moveit-servo ros-humble-ament-cmake-pytest gazebo libgazebo-dev qtbase5-dev python3-colcon-common-extensions python3-opencv python3-numpy python3-tqdm python3-pytest build-essential
sudo apt-get install -y --only-upgrade ros-humble-diagnostic-updater
```

The last command corrects a library version mismatch observed on the development machine: `twist_mux` needs `libdiagnostic_updater.so` from the newer `ros-humble-diagnostic-updater` package. A fresh installation should use the current package and does not need the development machine's temporary library copy.

From this directory, build the simulator, vision interfaces and vision nodes in a clean ROS environment:

```bash
./sim.sh build
```

## Launch and check

```bash
./sim.sh launch
```

The default launch opens Gazebo's window and starts MoveIt and MoveIt Servo. Its greenhouse home motion uses the measured arm joint pose, lifts the torso to 0.25 m (configurable with `home_torso_m`), and sets the head to `(0, -0.65)` rad. Servo starts after homing succeeds. For a headless run, use `./sim.sh launch gzclient:=False`. To attach the Gazebo window later, run `./sim.sh gui`; this loads the control panel and ROS package mesh paths without restarting the server. In another terminal, use the same `ROS_DOMAIN_ID` if you set one, then run:

The measured joint angles reproduce the tool pose relative to the robot base. The robot had driven before that snapshot (the wheel joints were around 3.78 and 4.35 rad), so the tool's world position on a fresh launch differs unless the base is placed at the same world pose. The greenhouse home motion checks the achieved joint positions before enabling Servo.

```bash
./sim.sh check
./sim.sh check --duration 60
./sim.sh reach
./sim.sh reach --execute
```

Closing the Gazebo window shuts down the full simulation, including its server. `sim.sh` also prevents overlapping greenhouse launches and reports an already running Gazebo server before trying to spawn another TIAGo. If you deliberately started another Gazebo world, stop that session before using this launcher.

Drive TIAGo directly in the Gazebo window. Hold an arrow button in the **TIAGo base** panel, or focus the Gazebo scene and hold an arrow key or W/A/S/D. The **Base** speed slider continuously sets forward speed from 0.08 to 0.80 m/s and turning speed from 0.25 to 1.00 rad/s; it starts near 0.40 m/s. Reverse speed follows the slider up to TIAGo's controller limit of 0.20 m/s. The base stops when you release. Opposite keys cancel, and you can hold a forward and turning key together. The STOP button stops immediately; switching away from Gazebo also stops the base. The panel displays the live **color camera** from `/head_front_camera/rgb/image_raw`; click **Hide color camera** to make the panel smaller and **Show color camera** to restore it. The optional `./sim.sh drive` terminal control remains available, but is not needed for normal use.

The first check waits for one message from each stream. `--duration` measures sustained wall-clock rates and the longest gap. `reach` is a separate ground-truth planning check: it plans an arm and torso motion to a point 15 cm along the mesh normal of `flower_left_01_1`, preserving the current tool orientation; `--execute` sends that slow trajectory to the simulator. The checked topics are:

| Sensor or state | ROS topic |
| --- | --- |
| RGB image | `/head_front_camera/rgb/image_raw` |
| Depth image | `/head_front_camera/depth/image_raw` |
| RGB-D point cloud | `/head_front_camera/depth/rgb/points` |
| IMU | `/base_imu` |
| 2D lidar | `/scan_raw` |
| Joint states | `/joint_states` |
| Base odometry | `/mobile_base_controller/odom` |

MoveIt exposes `/move_action` and `/execute_trajectory`, and the simulated arm exposes `/arm_controller/follow_joint_trajectory`. The base accepts `geometry_msgs/msg/Twist` on `/mobile_base_controller/cmd_vel_unstamped` for manual driving. The launch leaves autonomous navigation off. The two raised beds are added to MoveIt's collision scene; plants and flowers remain visual targets. A static `world → odom` transform supplies the initial alignment. In vision mode, Gazebo localization creates `gazebo_world` and the bed updater refreshes their odom-frame poses at 2 Hz so they follow drift corrections.

## Simulated Touch X control of the end effector

The Gazebo panel sends a clutched Cartesian velocity in `base_link`, in metres/second and radians/second. MoveIt Servo converts it to seven arm joint commands and sends them to `/arm_controller/joint_trajectory`. It uses the `arm` group because TIAGo's torso is a separate controller. The tool frame is `arm_tool_link`. The same ROS input topics can later be supplied by a Touch X adapter. One `./sim.sh launch` starts the simulator, runs the greenhouse home motion, then starts Servo and the gate; no separate hand window or Servo command is needed.

Focus the Gazebo scene. Hold **Ctrl** while holding a movement key; Ctrl is the arm clutch/deadman. Without Shift, **I/K** move the tool forward/back along base X, **J/L** left/right along base Y, and **U/O** up/down along base Z. Add **Shift** while holding Ctrl to use the same pairs for roll, pitch, and yaw respectively. Release Ctrl or the movement key to stop. Wait for **Arm Servo ready** after startup homing completes. Arrow keys and W/A/S/D continue to drive the base; pressing Ctrl stops an active base command. Space is left to Gazebo and is not a robot control key. The chosen arm combinations do not overlap [Gazebo Classic's documented shortcuts](https://classic.gazebosim.org/hotkeys).

Start with the tool clear of the bed and plant. The separate **Tool** speed slider continuously sets translation from 0.01 to 0.15 m/s and rotation from 0.05 to 0.60 rad/s; it starts near 0.06 m/s and 0.25 rad/s. Changing the slider while holding a key updates the command immediately. The shared gate caps any input at 0.15 m/s and 0.60 rad/s and stops when clutch or twist messages are older than 0.20 seconds. Servo also applies its collision and singularity limits. The plants themselves have no collision geometry, so use low speeds near flowers and do not use this to test flower contact. If the panel stays on **Arm Servo: waiting**, check the launch terminal for Servo errors and confirm `moveit:=True`.

If the tool slows or stops while a key is held, the panel now shows Servo's reported cause for two seconds: singularity, collision, or joint limit. The arm teleop uses only the seven arm joints; the torso does not move with it. Move the tool back from the limit, change its orientation, or reposition the base for more reach. The panel can show **ready** even when a movement direction is blocked, so check the reason shown during the attempted motion. You can also watch `ros2 topic echo /strawberry/servo_status` while holding a key: `0` means no warning, `1` or `6` means slowing near a singularity, `2` means stopped at a singularity, `3` means slowing near collision, `4` means stopped for collision, and `5` means stopped at a joint bound.

For the Touch X bridge later, publish `geometry_msgs/msg/TwistStamped` to `/strawberry/hand_twist` with `header.frame_id=base_link`, and `std_msgs/msg/Bool` to `/strawberry/hand_clutch` while its physical clutch/deadman is held. Both should be published at about 20 Hz. Convert device pose changes into bounded Cartesian velocities using a calibrated device-to-robot rotation and scale; do not send raw device coordinates as robot coordinates. Keep the gate and Servo unchanged. Run only one hand input source at a time. A future feedback path must separately define contact sensing and force limits.

To check the live path, compare `ros2 topic echo /strawberry/hand_twist`, `/strawberry/servo_twist`, `/strawberry/servo_status`, `/arm_controller/joint_trajectory`, and `ros2 run tf2_ros tf2_echo base_link arm_tool_link`. Confirm the tool moves in the commanded direction and stops on release. Do not run `./sim.sh reach --execute` during Servo teleoperation; both would command the same arm controller.

## Live flower vision and staged arm approach

`./sim.sh launch` and `./sim.sh gazebo --headless` start the colour/depth detector, tracking, target selection, Gazebo localization and the staged motion controller. Do **not** launch a second copy of `flower_vision.launch.py`. The default near-flower start is `(0.10, 0.75, 90°)`, the closer base placement used for staged approach. Startup homes the torso to **0.25 m** (override with `home_torso_m`) so the corrected finger-front point can reach the aligned stand-off. Automatic approach keeps that torso height fixed. Override base placement with `start_x`, `start_y`, `start_yaw`; the robot must be positioned where the arm can reach and align.

The camera measures flowers at image time, then tracking transforms them into drift-corrected `gazebo_world`. Once a reliable selected flower is locked, its **position and normal remain fixed in that frame**, including if the camera view becomes obstructed or the detector stops seeing it. Original `last_seen` is retained, not rewritten. The robot's current transform supplies its changing relationship to the fixed target. Robot TF, localization and corrected bed collision-scene updates must remain fresh.

The control point is **`flower_contact_tip`**, the midpoint between the PAL gripper's finger fronts. The visual STL extends 0.09875 m beyond `gripper_grasping_frame`, placing this point approximately **0.23995 m ahead of `arm_tool_link`**. Live TF supplies the wrist-to-grasp transform; the measured geometry offset is applied for planning, FK speed checks and display. The controller publishes this virtual contact frame on static TF. Parameters `tip_reference_frame`, `tip_offset_xyz` (default `[0.09875, 0, 0]`) and `tip_frame` describe the simulated tool; a different tool needs its own measured offset.

The motion has three stages:

1. **Positioning:** move the contact tip to a point **0.15 m outward along the flower normal**. Try a complete collision-checked Cartesian connector first; use a collision-aware joint-space connector when a straight path cannot be completed.
2. **Aligning:** hold the contact tip at the stand-off while rotating the wrist's +X pointing axis along the inward flower normal. Try alternative wrist rolls, since the blossom does not constrain roll. Incomplete paths are rejected.
3. **Approaching:** follow a complete straight Cartesian path inward along the frozen normal, ending with the contact tip at the flower centre within **3 mm**. Nominal positioning and inward speed limits are 0.03 m/s and 0.005 m/s. Forward kinematics verifies actual contact-tip speed before the MoveIt timing profile is uniformly slowed, preserving smooth joint motion.

Motion uses the seven-joint **arm** group; it does not drive the base or move the torso. Servo is paused during planned trajectory execution. The existing gate acknowledges exclusive arm ownership, blocks manual arm input and independently cancels the owned goal if the controller heartbeat disappears. Base movement beyond 1 cm or 0.02 rad during execution cancels the motion. Robot collision checks and joint limits remain active. Plants/flowers still have no contact physics, so reaching means geometric arrival rather than sensed contact.

In Unity, **T** shows flower targets. Click or **Tab** to choose; **Auto select flower** returns to automatic selection. Blue connects the live contact tip to the stand-off. Green shows the stand-off-to-flower normal segment. The current segment is highlighted; during the inward stage the live guidance connects the contact tip directly to the flower. A locked target remains visible through camera occlusion. The panel shows the stage and stop reason. The optional tool ball shares the connector's contact-tip endpoint. Imported plant geometry is corrected by a local 90° vertical-axis rotation so it matches Gazebo; perception markers keep their measured world positions. The cyan ball is the stand-off; the selected flower ball is the estimated contact center. The separate ground-truth overlay retains the original approximate CSV positions and is for reference.

Approach starts **disabled**. In a sourced second terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 service call /strawberry/enable_flower_control std_srvs/srv/SetBool '{data: true}'
```

Cancel and restore manual control using **Space**, the Unity **Stop approach** button, or:

```bash
ros2 service call /strawberry/enable_flower_control std_srvs/srv/SetBool '{data: false}'
```

Wait for cancellation/Servo restoration before manual motion. After a stop, disable then re-enable to retry; calling true repeatedly does not start a new attempt. An explicit change of target cancels the active motion. A restarted controller cannot inherit an already enabled mode and start moving automatically. A stale/orphaned execution remains interlocked until stopped; restart the simulation if the motion controller has died. A motion attempt has a 180 s timeout.

| Topic | Content |
| --- | --- |
| `/flower_vision/flowers`, `/flower_vision/ranked` | Live tracks and advisory ranking |
| `/flower_vision/select_id` | Operator request (`Int32`); -1 returns to auto |
| `/flower_vision/selected_target`, `/flower_vision/selected_id` | Live selector output; can disappear when occluded |
| `/strawberry/flower_motion_state` | Authoritative locked target, stage, reason, contact-tip position and motion ownership |
| `/flower_vision/markers`, `/flower_vision/selected_markers` | RViz markers; Fixed Frame `gazebo_world` |
| `/flower_vision/debug_image` | Camera overlay |
| `/strawberry/flower_pose_base`, `/strawberry/flower_pose_ee`, `/strawberry/flower_pose_fixed` | Passive observation-time diagnostics |
| `/strawberry/flower_scene_ready` | Successful corrected collision-scene heartbeat |

Use `ros2 topic echo /strawberry/flower_motion_state --once` for a controller status snapshot. Optional transient flower TF frames are disabled to avoid stale-frame warnings in MoveIt. Camera, robot and Gazebo-localization TF remain enabled. Raised-bed collision poses follow the world correction at 2 Hz.

The main launch shares `flower_standoff_m` (default 0.15 m) across vision, clearance geometry and motion. To inspect the old camera/demo pipeline, use `flower_vision:=False flower_demo:=True`: this retains the legacy position-only Servo controller and its short-range limits. The separate `reach` helper remains a ground-truth arm/torso planning check and must not run during automatic or manual arm control.

```bash
./sim.sh build
./sim.sh test
# A separate isolated test world runs the complete motion, cancellation and occlusion checks:
./sim.sh test-live
```

Live evaluation can be enabled with `flower_evaluate:=True flower_output_dir:=/absolute/path`. See [`docs/STAGED_FLOWER_APPROACH.md`](docs/STAGED_FLOWER_APPROACH.md) for the current design, tests and limitations. The earlier integration checks remain in [`docs/FLOWER_VISION_INTEGRATION.md`](docs/FLOWER_VISION_INTEGRATION.md).

A headless integration check on 2026-10-22 confirmed that Servo started, a brief 0.01 m/s upward command produced 19 nonzero gated twists and 103 arm-controller trajectory messages, Servo status remained `0`, and the largest observed arm-joint change was 0.013 rad. A later full `./sim.sh launch` completed TIAGo's home motion before starting Servo. In the Gazebo window, a short Ctrl+U hold produced 16 panel twists and 12 gated upward twists at 0.025 m/s; release produced zero commands. These checks did not evaluate flower contact.

After the speed-slider update, a live GUI check produced about 0.79 m/s forward base commands and 0.149 m/s upward tool commands at the slider maxima. A short higher-speed arm hold produced 23 controller trajectories, 0.114 rad of arm-joint motion, and Servo status `0`. The controller's reverse limit remained 0.20 m/s even when its ROS parameter was changed during a run, so the panel respects that cap.

The near-flower start uses a local copy of PAL's TIAGo launch file to give Gazebo the robot pose **at spawn time**. Moving the already spawned robot with Gazebo's state service caused unstable physics, so that method was removed. To use PAL's original origin spawn, pass `near_flower_start:=False` when launching. The start coordinates can be changed with `start_x`, `start_y`, and `start_yaw` launch arguments.

`sim.sh` starts a clean ROS environment for this workspace so an already sourced `ros2_ws` overlay does not affect this simulation. It does not change that other workspace.

## Regenerate the greenhouse

```bash
python3 src/strawberry_greenhouse_sim/scripts/generate_world.py
./sim.sh build
```

The custom plants and structure have shadows disabled because rendering shadows stalled the Gazebo Classic depth camera on this host. The roof and walls use pale opaque panels: transparent panels caused severe depth and simulation slowdowns. The two existing bed collision boxes remain 8.3 × 0.85 × 0.34 m; their visible timber walls and soil now form one trough per row. The flat ground collision plane remains under the sand-colored visual finish, so the robot drives on level ground. The three local 1K textures for wood, soil, and ground are CC0 downloads; see their [sources and license](src/strawberry_greenhouse_sim/models/greenhouse_materials/ATTRIBUTION.md).

All 16 plants reuse the static textured leaves, stems, and flowers adapted from the Apache-2.0 Plant2SimDynamics asset; see its [attribution](src/strawberry_greenhouse_sim/models/textured_strawberry_trial/ATTRIBUTION.md). The two beds face the aisle, with small yaw changes among plants. There is no plant-body collision or dynamics. [View the earlier robot RGB frame](docs/all_textured_plants_rgb.png). Reusing one mesh is still visually repetitive; realistic YOLO training will require more plant variants and lighting. Touch X and Meta Quest were added after this first simulation stage; their current source and setup are in [`cogrobo_quest3/`](../cogrobo_quest3/README.md).

## Enclosed greenhouse check (2026-10-20)

- The greenhouse keeps the 9.9 × 5.3 m footprint and a 2.25 m center aisle. Each end has a 2.2 m wide opening on the aisle. The plant meshes and 32 flower target coordinates are unchanged.
- [View the current robot color-camera frame](docs/enclosed_greenhouse_rgb.png), showing the timber rim, textured soil, and enclosed wall behind the strawberry plant.
- A GUI launch with MoveIt received 11.83 Hz RGB and 11.75 Hz depth over 12 seconds, with no gap longer than 0.19 seconds; lidar, odometry, and IMU also streamed. Simulation speed was 0.68× real time, close to the earlier roughly 0.65–0.71× baseline.
- The first transparent-panel trial fell to 0.15× simulation speed and had roughly 12-second sensor gaps. The final opaque panels restored the stream rates above.

## Verified baseline on this machine (2026-10-20)

- Fresh headless launch worked with the upgraded system `libdiagnostic_updater.so`; no fallback library path was needed.
- Direct Gazebo spawn at `(0.10, 0.75, 90°)` kept the base stationary for more than two minutes, including a slow arm approach. The camera view showed the selected flower.
- A 60-second check received 719 RGB and 719 depth images, about 12 Hz each in wall time, with longest gaps of 0.19 and 0.29 seconds. The simulation ran at about 0.71 times real time. The camera publishes reliably; the check uses matching reliable ROS QoS for images.
- MoveIt loaded OMPL. A collision-aware plan with both raised beds present executed successfully, leaving `arm_tool_link` 0.158 m from the flower center. The optional CHOMP pipeline logged an initialization error, but did not block OMPL.
- A short backward manual command moved the base about 0.022 m in odometry; Gazebo world pose moved away from the bed. Planning toward the flower still worked after the base moved.

The RGB and depth rate is suitable for this wiring stage, but below the camera model's nominal 30 Hz. The scene has no flower contact or pollination dynamics.

## Textured plant trial (2026-10-20)

- The first trial replaced only `strawberry_left_01` with static textured branch, leaf, and flower meshes. It had two visible open flowers and no bud. All 16 plants now use that asset.
- TIAGo's RGB camera shows textured leaves and white flowers; the depth camera resolves the plant. [View the captured RGB frame](docs/textured_plant_trial_rgb.png).
- In a 20-second run, RGB and depth each delivered 243 frames (12.15 Hz wall), comparable to the procedural baseline. The depth image had valid measurements across the frame.
- A clean MoveIt-enabled launch aimed the head and planned 116 points toward the upper trial flower without executing the arm trajectory.

## All textured plants and held controls (2026-10-20)

- The generated world has 16 unique textured plant instances and 32 unique open-flower labels. Both beds' blossoms face the aisle; `flower_left_01_1` kept its previous approximate coordinates.
- A 10-second check in the all-textured world received 123 RGB and 123 depth frames (12.29 Hz wall) with simulation speed 0.67× real time. The Gazebo server and GUI stayed running.
- One held Down-arrow press generated 27 nonzero `/key_vel` commands over 1.29 seconds, followed by a zero command on release.
- Pressing Space while Down remained held stopped motion and prevented it from restarting until Down was released and pressed again. After the test, TIAGo was reset to the near-flower start.
- MoveIt planned 139 trajectory points toward `flower_left_01_1` in the all-textured world, without executing the arm trajectory.

## Launch reliability fix (2026-10-20)

- The previous PAL launch left `gzserver` and robot controllers alive when `gzclient` closed or crashed; the next launch then failed with duplicate entity and controller errors. The greenhouse launch now shuts down all its processes when either Gazebo process exits, and `sim.sh` rejects overlapping launches.
- The custom GUI panel now uses a private ROS context so its ROS subscription does not replace Gazebo's process signal handlers. A full GUI launch passed the live sensor check, and a subsequent GUI termination shut down `gzserver`. A second GUI run also started and closed cleanly.
- The earlier spontaneous `gzclient` signal 11 has not been reproduced or traced to a specific library. The shutdown change prevents that failure from leaving a server behind. MoveIt may log a signal 11 during shutdown from its own ROS library cleanup; its startup and planning worked during the baseline tests.
