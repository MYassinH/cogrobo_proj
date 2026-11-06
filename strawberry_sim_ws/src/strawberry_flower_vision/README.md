# strawberry_flower_vision

Flower detection, contact point and pose estimation for the strawberry greenhouse simulation (TIAGo, ROS 2 Humble, Gazebo Classic 11). It uses TIAGo's head RGB-D camera (Orbbec Astra model) and publishes, for every blossom:

- the **contact point** (blossom centre on the petal plane),
- the **facing direction** (petal-plane normal, toward free space),
- a **standoff pose** for the haptic guidance (15 cm out along the normal),
- an **approach clearance** count (depth points inside the approach cylinder),
- a stable **track id** and a TF frame `flower_<id>`.

A selector node ranks the flowers and publishes the target to approach, either chosen automatically or by the operator.

Two packages:

| Package | Contents |
| --- | --- |
| `strawberry_vision_msgs` | `FlowerDetection.msg`, `FlowerDetectionArray.msg` |
| `strawberry_flower_vision` | nodes, launch file, config, mesh-derived ground truth, offline tools, tests |

## Build

Put both folders in `strawberry_sim_ws/src/` next to `strawberry_greenhouse_sim`, then:

```bash
sudo apt-get install -y python3-opencv python3-tqdm python3-numpy
cd strawberry_sim_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --base-paths src --packages-select strawberry_vision_msgs strawberry_flower_vision
source install/setup.bash
```

`./sim.sh` clears inherited overlays and sources `install/setup.bash`, so the new packages are visible to it after this build. The YOLO detector is optional and needs `pip install ultralytics`.

## Run with the simulation

```bash
# Integrated simulator: starts vision, localization, selection and the controller adapter.
./sim.sh launch
# Do not launch a second copy of vision beside the default integrated launch.
```

In RViz (start it with `rviz2 --ros-args -p use_sim_time:=true`, fixed frame `gazebo_world`) add: MarkerArray `/flower_vision/markers` and `/flower_vision/selected_markers`, Image `/flower_vision/debug_image`, and TF. Drive the base with the Gazebo panel; flowers are added to the map as they come into view.

The main launch shares `flower_standoff_m` (default 0.15 m) across perception and control. To run this package alone for perception/RViz experiments, disable integrated vision with `./sim.sh launch flower_vision:=False`, then launch this package in a second sourced terminal. The camera-mode controller is not connected to those standalone detections.

Launch arguments:

| Argument | Default | Meaning |
| --- | --- | --- |
| `detector` | `color` | `color` (no training) or `yolo` |
| `standoff_distance` | `0.15` | stand-off and clearance-cylinder length in metres |
| `model_path` | `""` | YOLO weights for `detector:=yolo` |
| `gazebo_localization` | `true` | publish poses in `gazebo_world`, anchored to Gazebo's true robot pose (see below) |
| `target_frame` | `world` | frame of all published poses when `gazebo_localization:=false` |
| `selector` | `true` | start the target selector |
| `selection_mode` | `auto` | `auto` or `manual` (only operator choices) |
| `check_reachability` | `true` | ask MoveIt `/compute_ik` about each standoff pose |
| `evaluate` | `false` | score detections against ground truth live |
| `record` | `false` | record a labelled dataset |
| `output_dir` | `""` | folder for evaluation or recording |

All other parameters are in `config/flower_vision.yaml`.

## Interface for the haptic and VR parts

| Topic / frame | Type | Content |
| --- | --- | --- |
| `/flower_vision/flowers` | `FlowerDetectionArray` | all tracked flowers, stable ids, in `gazebo_world` |
| `/flower_vision/detections` | `FlowerDetectionArray` | this frame only (`id = -1`), for evaluation |
| `/flower_vision/ranked` | `FlowerDetectionArray` | tracked flowers sorted by `score` |
| `/flower_vision/selected_target` | `FlowerDetection` | the flower to approach |
| `/flower_vision/select_id` | `std_msgs/Int32` | operator choice; `-1` returns to auto |
| `/flower_vision/markers`, `/flower_vision/selected_markers` | `MarkerArray` | spheres, approach arrows, ids |
| `/flower_vision/debug_image` | `Image` | camera image with boxes and normals |
| Optional TF `gazebo_world -> flower_<id>` | | debug only; `flower_vision.publish_tf` is off by default |
| Optional TF `gazebo_world -> selected_flower`, `selected_flower_standoff` | | debug only; `flower_target_selector.publish_tf` is off by default |

Pose convention (see `msg/FlowerDetection.msg`):

- `contact_pose` origin = contact point; **+Z = facing direction** (out of the blossom); +X horizontal. Roll about +Z carries no meaning for a round blossom.
- `approach_direction` = **-Z**: the tool moves along it to touch the centre.
- `standoff_pose` = `contact_pose` moved `standoff_distance` along +Z.

A natural virtual fixture for the haptic side is a cone or cylinder between the selected message's `standoff_pose` and `contact_pose`. Use these stamped message fields and `last_seen` for control.

Flower and selected-target TF frames are disabled by default. Removed tracks and cleared selections stop updating their frames, but MoveIt can retain the old frame names and repeatedly fail to transform them after robot TF history expires. RViz markers, Unity and the controller use stamped messages, so they do not require flower frames in robot TF. Enable `publish_tf: true` separately on either node only for TF debugging. After disabling it, restart the full simulator/MoveIt to clear frames already cached by the old session.

## Ground truth

`data/flower_ground_truth_mesh.csv` holds all 32 flowers with position, facing direction and diameter. It was computed from the plant mesh, not measured from images:

1. split the `flower1` node of `AG06_7.dae` into its two blossoms,
2. take each blossom's area-weighted centroid and petal-plane normal (oriented away from the stalk), and its diameter (3.9 and 4.0 cm),
3. apply each plant's `<include>` pose from the world file.

The team's `flower_ground_truth.csv` positions agree within 0.9 to 1.2 cm, which fits their note that they were measured on visible petal surfaces. In the mesh frame, the lower blossom (`_0`) faces the aisle and tilts upward; the upper blossom (`_1`) faces almost straight up. Regenerate after any change to the world:

```bash
ros2 run strawberry_flower_vision generate_ground_truth
```

The CSV keeps the team's columns (`name,x,y,z,roll,pitch,yaw,stage`) and adds `nx,ny,nz,qx,qy,qz,qw,diameter`, so `verify_reach.py` can read it too.

## Evaluation

Live, while driving or sweeping the head:

```bash
ros2 launch strawberry_flower_vision flower_vision.launch.py evaluate:=true output_dir:=~/eval/run1
```

The evaluator decides which ground-truth flowers are visible in each frame (inside the image, within range, and not hidden behind leaves according to the depth image), matches detections within 5 cm, and reports precision, recall, position error (mm), normal error (degrees) by range, and latency. A detection of a real flower that the visibility test called hidden is counted under `partially_hidden_detections`, not as a false positive. Results go to `summary.json` and `detections.csv`.

Ground truth is in the Gazebo world frame. The team's `world` frame is the static `world -> odom` transform plus wheel odometry, and odometry drifts: in one test drive it was off by 1.9 m and 66 degrees, so every flower position in `world` was wrong and nothing matched.

`gazebo_localizer` fixes this for the simulation. It reads TIAGo's true pose from Gazebo (`/get_entity_state`, from the `gazebo_ros_state` plugin already in the world) and publishes `odom -> gazebo_world`, so `gazebo_world` is the true Gazebo origin. It is a child of `odom`, so the team's TF tree is unchanged. The launch file starts it and uses `gazebo_world` for all outputs by default. Other parts of the project (haptics, VR) should use `gazebo_world` too, or transform into the robot base frame, which is unaffected by drift.

## Dataset and YOLO

Gazebo Classic has no segmentation camera, so labels are generated by projecting the mesh ground truth into each image and keeping the white pixels at the blossom's depth.

```bash
# record while moving the head over a grid (and/or driving)
ros2 launch strawberry_flower_vision flower_vision.launch.py record:=true output_dir:=~/flower_dataset/run1
ros2 run strawberry_flower_vision head_sweep
# check previews/ by eye, then train (GPU recommended)
ros2 run strawberry_flower_vision train_yolo --datasets ~/flower_dataset/run1 --epochs 100
ros2 launch strawberry_flower_vision flower_vision.launch.py detector:=yolo model_path:=~/flower_yolo/train/weights/best.pt
# score any detector on a recorded dataset, offline
ros2 run strawberry_flower_vision evaluate_dataset --dataset ~/flower_dataset/run1 --overlays
```

The colour detector is enough for the current world, where blossoms are the only small white objects within 1.6 m. A trained model becomes necessary once buds, fruit, other white objects or lighting changes are added. With one plant mesh repeated 16 times, a YOLO model will overfit, so the validation split should come from a different part of the greenhouse or a changed scene.

## Testing without Gazebo

```bash
# render RGB-D frames of the same plant meshes, with exact ground truth
ros2 run strawberry_flower_vision render_scene --frames 40 --noise --output /tmp/render
# score the pipeline on them
ros2 run strawberry_flower_vision evaluate_dataset --dataset /tmp/render
# or replay them as the head camera topics and run the full ROS graph
ros2 run strawberry_flower_vision dataset_replay --ros-args -p dataset:=/tmp/render
ros2 launch strawberry_flower_vision flower_vision.launch.py use_sim_time:=false evaluate:=true
# unit tests
python3 -m pytest src/strawberry_flower_vision/test
```

`render_scene` is a NumPy rasteriser of the plant meshes, beds, floor and walls with flat lighting. It is a test aid, not a replacement for Gazebo's renderer.

## Results

**Gazebo** (292 frames recorded in the greenhouse with `record:=true` and `head_sweep` at 3 spots, true camera poses from `gazebo_localizer`; colour detector):

| Precision | Recall | Position error, median / p95 | Normal error, median | Time per frame |
| --- | --- | --- | --- | --- |
| 1.00 | 0.97 | 4.7 / 9.3 mm | 1.5 deg | 26 ms |

**Gazebo, live** (driving past both beds, `evaluate:=true`, 669 evaluated frames, 10 different flowers):

| Robot | Precision | Recall |
| --- | --- | --- |
| stopped | 1.00 | 0.98 |
| moving | 1.00 | 0.89 |
| all | 1.00 | 0.94 |

Position error 6.4 mm median (9.6 mm p95), normal error 1.6 deg median.

Most misses happen while the robot turns (median 18 deg/s, against 3 deg/s for matched frames): the image and the pose then do not line up exactly in time, so the flower lands 5 to 30 cm off. For approaching a flower the robot stands still, where recall is 0.98.

Upper blossoms (`_1`, facing up) reach about 4 mm and under 1 deg. Lower blossoms (`_0`) have a steady 6 to 8 mm and 10 to 20 deg offset on every plant: their petals form a cup, and the plane fitted to the visible petals tilts with the viewpoint. The same pattern shows on rendered frames.

**Rendered frames** (`render_scene`, 40 TIAGo-like head views per set, 0.6 to 1.6 m):

| Detector | Depth | Precision | Recall | Position error, median / p95 | Normal error, median / p95 | Time |
| --- | --- | --- | --- | --- | --- | --- |
| colour | clean | 1.00 | 1.00 | 2.7 / 6.8 mm | 1.5 / 19.5 deg | 20 ms |
| colour | noisy (structured-light model) | 1.00 | 1.00 | 3.0 / 7.6 mm | 2.5 / 24.0 deg | 22 ms |
| YOLO11n-seg, 8 CPU epochs on 180 other rendered frames | noisy | 0.96 | 1.00 | 4.1 / 7.5 mm | 2.7 / 17.4 deg | 150 ms (CPU) |

The YOLO row only shows that recording, training and the YOLO backend work end to end; it is not a tuned model.

**What the checks remove** (found on the Gazebo frames and live runs):

- Sand-floor and wall texture: white specks lying in the same plane as their surroundings. A vectorised pre-check (`color.prefilter_flat_max`) and the world height limits (`height`) remove them; on the floor texture the old detector found about 350 false flowers per view and the current one none.
- Leaf depth error: the leaves are flat squares with a transparent texture. The Gazebo Classic depth camera ignores the transparency, so a blossom seen through a transparent part gets the leaf square's depth, 7 to 18 cm too close. Its surroundings then lie on the same plane, so `checks.max_surround_coplanar` (0.30; real blossoms scored at most 0.28, these 0.31 to 0.52) removes it. Such a blossom is reported as not seen rather than at a wrong position.
- TIAGo's own arm at the bottom edge of the image, about 0.34 m away: `near` is 0.45 m (the closest real flower was 0.66 m).

## Known limitations

- From a single view the visible face is the one toward the camera, so the normal always points to the camera side. A blossom seen from behind gets a flipped normal. The evaluator reports this case as `seen_from_behind`.
- Blossoms seen edge-on give unreliable normals; `pose_quality` drops and the selector scores them lower.
- Lower blossoms have a steady 10 to 20 deg normal offset (cup-shaped petals, see Results).
- Blossoms behind a leaf can't be located while the Gazebo depth camera shows the leaf square in front of them; they are dropped, not mislocated. Seen from another position they are found again.
- Precision while driving depends on `gazebo_localizer` keeping up with fast turns; drive slowly when evaluating.
- All 32 flowers are `open`; there are no buds or wilted flowers in the world yet, so stage classification is not tested.
- The flowers are static and have no collision. Clearance only counts depth points in the approach cylinder; it does not model contact.

## Notes for the team

- `verify_reach.py` uses the orientation quaternion `(0.697, 0.029, 0.716, -0.002)` for "tool pointing forward". In `tiago_description`, `arm_tool_joint` (rpy 90, -90, 180 deg from `arm_7_link`) makes `arm_tool_link` **+X** the pointing axis. That quaternion puts +X up and +Z forward. The selector here uses +X as the approach axis (`tool_axis: x`). The selector's current-orientation IK remains advisory for ranking. The integrated staged controller independently locks the target, plans the grasp-reference connector, aligns +X with the inward normal and follows the final line to the centre; see `strawberry_sim_ws/docs/STAGED_FLOWER_APPROACH.md`.
- Images arrive at about 12 Hz wall time; the perception node keeps only the newest frame, so it never lags behind the camera.
- The perception node uses image-time TF only. Set `allow_latest_tf: true` only for debugging, since the newest TF gives wrong poses while the robot or head moves.

## Integrated locked approach

The main simulator now uses `/strawberry/flower_motion_state` as its authoritative locked-target/stage output. Live selector eligibility can change when the arm occludes the flower; this does not move or clear an already locked goal. New acquisition still requires reliable recent depth/normal data, and actual motion uses complete collision-checked MoveIt paths. Unity preserves the locked target and draws the live grasp connector plus inward normal segment.
