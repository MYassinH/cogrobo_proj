# Strawberry greenhouse simulation

This ROS 2 Humble workspace starts a TIAGo mobile manipulator in a Gazebo Classic 11 strawberry greenhouse on Ubuntu 22.04. The scene has two continuous timber planters, a sand-colored drivable floor, framed walls and a pitched roof, and 16 textured strawberry plants with two open blossoms each. The mesh has no buds, so the current world has 32 open flowers and no buds.

The flower positions and stages are recorded in [`flower_ground_truth.csv`](src/strawberry_greenhouse_sim/worlds/flower_ground_truth.csv) in the Gazebo world frame. The two mesh-local flower points were measured from the first plant with the RGB-D camera, then transformed to the other plants; they are approximate until the mesh is annotated directly. The `open` labels are visual annotations, not a biological pollination model. The default start puts TIAGo at world pose `(0.10, 0.50, 90°)` facing the left bed, near `flower_left_01_1` at approximately `(0.139, 1.379, 0.688)` m. The head tilts down to show the plant.

## Install and build

Use an Ubuntu 22.04 amd64 desktop with a graphical display. First install [ROS 2 Humble for Ubuntu](https://github.com/ros2/ros2_documentation/blob/humble/source/Installation/Ubuntu-Install-Debs.rst), including `ros-humble-desktop`. The repository is private, so accept the GitHub collaborator invitation and [configure SSH access](https://docs.github.com/en/authentication/connecting-to-github-with-ssh) before cloning it:

```bash
git clone git@github.com:MYassinH/cogrobo_proj.git
cd cogrobo_proj/strawberry_sim_ws
```

Install the simulator, TIAGo packages, and build tools:

```bash
sudo apt-get update
sudo apt-get install -y ros-humble-tiago-gazebo gazebo libgazebo-dev qtbase5-dev python3-colcon-common-extensions build-essential
sudo apt-get install -y --only-upgrade ros-humble-diagnostic-updater
```

The last command corrects a library version mismatch observed on the development machine: `twist_mux` needs `libdiagnostic_updater.so` from the newer `ros-humble-diagnostic-updater` package. A fresh installation should use the current package and does not need the development machine's temporary library copy.

From this directory, build the greenhouse package:

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src/strawberry_greenhouse_sim --symlink-install --packages-select strawberry_greenhouse_sim
```

## Launch and check

```bash
./sim.sh launch
```

The default launch opens Gazebo's window and starts MoveIt. For a headless run, use `./sim.sh launch gzclient:=False`. In another terminal, use the same `ROS_DOMAIN_ID` if you set one, then run:

```bash
./sim.sh check
./sim.sh check --duration 60
./sim.sh reach
./sim.sh reach --execute
```

Closing the Gazebo window shuts down the full simulation, including its server. `sim.sh` also prevents overlapping greenhouse launches and reports an already running Gazebo server before trying to spawn another TIAGo. If you deliberately started another Gazebo world, stop that session before using this launcher.

Drive TIAGo directly in the Gazebo window. Hold an arrow button in the **TIAGo base** panel, or focus the Gazebo scene and hold an arrow key or W/A/S/D. The **Speed** slider has five settings from 0.08 to 0.32 m/s; it starts at 0.16 m/s. Turning speed scales from 0.30 to 1.20 rad/s. The base stops when you release. Opposite keys cancel, and you can hold a forward and turning key together. Space or the STOP button stops immediately; switching away from Gazebo also stops the base. The panel displays the live **color camera** from `/head_front_camera/rgb/image_raw`; click **Hide color camera** to make the panel smaller and **Show color camera** to restore it. The optional `./sim.sh drive` terminal control remains available, but is not needed for normal use.

The first check waits for one message from each stream. `--duration` measures sustained wall-clock rates and the longest gap. `reach` plans a collision-aware arm and torso motion to a point 15.5 cm before `flower_left_01_1`; `--execute` sends that slow trajectory to the simulator. The checked topics are:

| Sensor or state | ROS topic |
| --- | --- |
| RGB image | `/head_front_camera/rgb/image_raw` |
| Depth image | `/head_front_camera/depth/image_raw` |
| RGB-D point cloud | `/head_front_camera/depth/rgb/points` |
| IMU | `/base_imu` |
| 2D lidar | `/scan_raw` |
| Joint states | `/joint_states` |
| Base odometry | `/mobile_base_controller/odom` |

MoveIt exposes `/move_action` and `/execute_trajectory`, and the simulated arm exposes `/arm_controller/follow_joint_trajectory`. The base accepts `geometry_msgs/msg/Twist` on `/mobile_base_controller/cmd_vel_unstamped` for manual driving. The launch leaves autonomous navigation off. The two raised beds are added to MoveIt's collision scene; plants and flowers remain visual targets. A static `world → odom` transform ties the CSV coordinates to the robot's initial odometry frame.

The near-flower start uses a local copy of PAL's TIAGo launch file to give Gazebo the robot pose **at spawn time**. Moving the already spawned robot with Gazebo's state service caused unstable physics, so that method was removed. To use PAL's original origin spawn, pass `near_flower_start:=False` when launching. The start coordinates can be changed with `start_x`, `start_y`, and `start_yaw` launch arguments.

`sim.sh` starts a clean ROS environment for this workspace so an already sourced `ros2_ws` overlay does not affect this simulation. It does not change that other workspace.

## Regenerate the greenhouse

```bash
python3 src/strawberry_greenhouse_sim/scripts/generate_world.py
colcon build --base-paths src/strawberry_greenhouse_sim --symlink-install --packages-select strawberry_greenhouse_sim
```

The custom plants and structure have shadows disabled because rendering shadows stalled the Gazebo Classic depth camera on this host. The roof and walls use pale opaque panels: transparent panels caused severe depth and simulation slowdowns. The two existing bed collision boxes remain 8.3 × 0.85 × 0.34 m; their visible timber walls and soil now form one trough per row. The flat ground collision plane remains under the sand-colored visual finish, so the robot drives on level ground. The three local 1K textures for wood, soil, and ground are CC0 downloads; see their [sources and license](src/strawberry_greenhouse_sim/models/greenhouse_materials/ATTRIBUTION.md).

All 16 plants reuse the static textured leaves, stems, and flowers adapted from the Apache-2.0 Plant2SimDynamics asset; see its [attribution](src/strawberry_greenhouse_sim/models/textured_strawberry_trial/ATTRIBUTION.md). The two beds face the aisle, with small yaw changes among plants. There is no plant-body collision or dynamics. [View the earlier robot RGB frame](docs/all_textured_plants_rgb.png). Reusing one mesh is still visually repetitive; realistic YOLO training will require more plant variants and lighting. Touch X and Meta Quest are later integrations and are not included in this first simulation stage.

## Enclosed greenhouse check (2026-10-20)

- The greenhouse keeps the 9.9 × 5.3 m footprint and a 2.25 m center aisle. Each end has a 2.2 m wide opening on the aisle. The plant meshes and 32 flower target coordinates are unchanged.
- [View the current robot color-camera frame](docs/enclosed_greenhouse_rgb.png), showing the timber rim, textured soil, and enclosed wall behind the strawberry plant.
- A GUI launch with MoveIt received 11.83 Hz RGB and 11.75 Hz depth over 12 seconds, with no gap longer than 0.19 seconds; lidar, odometry, and IMU also streamed. Simulation speed was 0.68× real time, close to the earlier roughly 0.65–0.71× baseline.
- The first transparent-panel trial fell to 0.15× simulation speed and had roughly 12-second sensor gaps. The final opaque panels restored the stream rates above.

## Verified baseline on this machine (2026-10-20)

- Fresh headless launch worked with the upgraded system `libdiagnostic_updater.so`; no fallback library path was needed.
- Direct Gazebo spawn at `(0.10, 0.50, 90°)` kept the base stationary for more than two minutes, including a slow arm approach. The camera view showed the selected flower.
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
