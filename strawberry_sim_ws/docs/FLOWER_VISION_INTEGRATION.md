# Flower vision integration — 2026-11-02

This records the earlier stand-off-only controller. The selected-vision mode is now superseded by [staged flower motion](STAGED_FLOWER_APPROACH.md); legacy camera/demo mode retains the old controller.

## What is connected

The supplied `strawberry_vision_msgs` and `strawberry_flower_vision` packages are copied into `src/`, alongside `strawberry_greenhouse_sim`. The original extracted delivery remains unchanged at the project root. The main launch starts vision by default; a second standalone vision launch must not run beside it.

The data path is RGB-D observation → camera-to-`gazebo_world` transform at image time → tracking and selection → contact/stand-off validation → position-only proportional arm approach → existing clutch gate → MoveIt Servo → arm controller. It keeps the existing 0.8/s gain, 3 cm/s approach cap, 1 cm tolerance, 25 cm initial-error limit, 5 cm jump limit and disabled-on-start control mode.

A shared launch argument, `flower_standoff_m` (default **0.15 m**), sets perception stand-off, clearance-cylinder length and controller/diagnostic geometry. The standalone `reach` helper defaults to the same distance and uses the mesh normal plus current tool orientation. It remains a separate ground-truth arm/torso planning check.

`flower_transform.py` supports mutually exclusive camera/demo and selected-vision inputs. Frame-neutral outputs are `/strawberry/flower_pose_fixed` and `/strawberry/flower_approach_point`; odom-suffixed compatibility topics exist only in camera mode. Vision diagnostics preserve actual `last_seen`; republishing an old track with a fresh header cannot refresh its control validity.

The selected-target controller additionally checks confirmed ID, stage, hits, confidence, plane quality, clearance, reachability, geometric consistency, actual observation age, localization/TF age and collision-scene heartbeat. ID changes and large jumps latch a stop. Delayed messages from a cleared selection cannot restart control. A missing collision-scene heartbeat stops the approach and requires the start-error check again on recovery.

The selector checks the arm group with the current EE orientation, matching position-only Servo. Normal-aligned IK remains an optional separate mode. IK results are invalidated on base-pose/tool-orientation changes, keyed by stand-off position and aged out after two seconds; results from an obsolete base context are discarded. Known-unreachable and obstructed candidates are excluded from selection.

The bed updater re-expresses fixed Gazebo bed geometry in odom at 2 Hz and publishes `/strawberry/flower_scene_ready` after successful MoveIt updates. This avoids pairing corrected targets with an old bed collision map after odometry drift. Initial waits keep processing TF and clock messages.

Unity receives live track IDs, positions, normals, stand-off positions, observation freshness and confirmed ROS selection alongside all 37 robot visual frames in `gazebo_world`. Click/Tab requests selection; Auto requests -1. Selection packets cannot enable movement. Stale markers turn grey and lose the approach waypoint. CSV ground truth has a separate display toggle. Old/demo streams retain local static selection.

## Run

From `strawberry_sim_ws`:

```bash
./sim.sh build
./sim.sh gazebo --headless
# Separate terminal:
./sim.sh unity
```

`./sim.sh launch` opens Gazebo instead. Both launch routes start perception automatically. The original start can have no target satisfying clearance and arm reachability; drive closer before attempting arm approach. Selection is independent of enabling arm control. Use the enable/disable service documented in the workspace README.

To inspect the supplied standalone package separately, launch the simulator with `flower_vision:=False`. For the old camera wiring demo, also set `flower_demo:=True`; both vision sources cannot be enabled together.

## Repeatable validation

```bash
./sim.sh build
./sim.sh test
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test-result --verbose

# Network/receiver checks isolated from the normal robot domain:
ROS_DOMAIN_ID=91 ROS_LOG_DIR="$PWD/run/ros_logs" \
  python3 -m pytest -q src/strawberry_greenhouse_sim/test/test_unity_control.py

# Stop any normal Gazebo/Unity viewer first. This test starts its own simulation,
# moves the simulated base and arm at bounded speeds, disables control and exits.
./sim.sh test-live
```

`test-live` uses ROS domain 92 and Gazebo port 11355. It measures a 14 cm preparation drive, tests a further short base drive, checks stable flower IDs/positions, Gazebo-to-TF alignment, both collision boxes, Unity selection round trips, all 37 robot frames, bounded arm approach and disable-stop behavior. Its launch lock uses `flock --no-fork` so the runner can signal the launch process and shut down its own simulation.

A running bridge can be inspected with `./sim.sh vision-check`; this expects an idle, ready selected target and an available UDP state port (close the Unity viewer first). Selection/motion test flags are restricted to domain 92. The optional `--converge` test checks full arrival at the 1 cm tolerance and is intentionally separate from the brief motion/stop smoke test.

Unity checks use an empty, unsaved play-mode scene and no robot sockets:

```bash
~/Unity/Hub/Editor/6000.0.66f2/Editor/Unity -batchmode -nographics \
  -projectPath "$PWD/vr_preview" -executeMethod VisionIntegrationChecks.Run \
  -logFile "$PWD/run/unity-vision-checks.log"
```

For installed offline tools:

```bash
ros2 run strawberry_flower_vision render_scene --frames 8 --noise --output run/vision-render
ros2 run strawberry_flower_vision evaluate_dataset --dataset run/vision-render --overlays
```

## Validation results

- All three ROS packages build successfully. The local Gazebo CMake configuration emits an upstream PkgConfig naming warning.
- Python suite after the TF correction: **49 passed**. Five ROS graph tests are deliberately skipped outside domain 91: four ROS/UDP receiver tests and one camera-to-diagnostics regression; all pass when run there. `sim.sh test` explicitly selects pytest so colcon does not silently discover zero tests with unittest.
- Unit regressions cover actual `last_seen`, invalid/future timestamps, frames, geometry, normals, stand-off mismatch, quality, obstruction, reachability, disabled mode, post-enable observations, target switches, stale TF, collision heartbeat loss, collision-box correction, obsolete IK responses and launch-source exclusivity.
- The supplied mesh-ground-truth consistency test runs against the actual neighboring simulation package. All 32 flower names match; the supplied mesh CSV agrees with recomputation within 0.1 mm. The original surface-point CSV differs by up to 11.8 mm.
- Four modified ROS nodes independently exit cleanly on SIGINT: transform, approach controller, command gate and Unity bridge.
- Unity player build succeeds. Automated checks pass for confirmed IDs, ROS-to-Unity coordinates, default-hidden ground truth, 15 cm stand-off display, stale-waypoint hiding and expired-track removal.
- Eight rendered noisy RGB-D frames pass through the installed rendering/evaluation entry points: 13 matches, no false positives or false negatives under the package visibility rules, 3.7 mm median position error and 3.3° median normal error. Four additional real flowers are counted separately as partially hidden detections.

The final automated Gazebo run passed all **21 live assertions** and shut down its server. After a measured 14.3 cm preparation drive, the base moved another 3.00 cm. The tracked flower kept its ID; its world estimate shifted 0.49 mm. Both collision boxes agreed with their world positions within 0.0001 mm in the simulated frame check. These frame-consistency numbers compare transforms derived from the same Gazebo localization source; they are not independent localization accuracy measurements.

A brief approach reduced position error from 22.85 cm to 22.24 cm. The gate sent zero on disable; the measured tool drift during the following 0.4 wall seconds was 0.0001 mm. All 37 Unity visual frames and manual/auto selection round trips were verified.

The live evaluator processed 317 frames across startup/head motion and the test drive: precision 98.0%, recall 97.6%, median position error 2.7 mm. These are short-run scene results, not a general benchmark.

Latest live measurements are in `run/vision-integration-result.json`; evaluator results are in `run/vision-evaluation-final/summary.json`. Local run artifacts are intentionally excluded from source control.

## Limits established by testing

The brief live approach moves toward the selected stand-off and stops on disable. **Full arrival is not established for the current home posture.** A longer test progressed from about 21.4 cm to 13.8 cm error, encountered Servo singularity slowing and lost target eligibility before reaching the 1 cm tolerance. Reposition the base/arm and re-enable as appropriate; this integration does not introduce a joint-space pre-position planner or bypass those checks.

The final live evaluation includes startup/head motion and the short drive, rather than a survey of all 32 flowers. It is not a general detector-performance benchmark. Single-view normals face the camera, lower cup-shaped petals can bias the plane normal, and leaf transparency can corrupt Gazebo depth. All flowers remain static/open, without contact physics. The controller preserves orientation and targets `arm_tool_link`, not a calibrated pollination tool tip.

During one test shutdown, the installed upstream MoveIt `move_group` process exited with signal 11 after SIGINT. This occurred after the live assertions; the simulation server stopped. Local node double-shutdown exceptions discovered in that run were corrected and separately tested. The vendor MoveIt shutdown issue is not resolved by this integration.

## Stale flower TF warning correction

The integration originally broadcast `flower_<id>`, `selected_flower` and `selected_flower_standoff` as dynamic TF frames. Removed tracks and cleared selections stop updating them. MoveIt retains the old frame names and tries to express them in `base_footprint` at those old times, after the moving robot's TF history has expired. This produces the repeated past-extrapolation warnings shown in the terminal.

Both vision nodes now default `publish_tf` to false, including in the shipped YAML. Only the optional flower debug transforms are disabled; camera/robot/Gazebo localization TF remains active. The stamped detection and selection messages, RViz markers, Unity targets, EE diagnostics and actual-observation freshness checks continue to operate. No old estimate is relabelled with a new observation timestamp to conceal the warning.

Restart the full simulator and MoveIt after this change. Restarting just the vision publishers cannot remove flower frames that MoveIt already cached.

Regression coverage checks the default config, selected-message/marker output with debug TF disabled, opt-in debug TF, selection clearing, and an isolated ROS camera → detection → selection → EE-diagnostics graph followed by flower disappearance. Run the ROS regression with:

```bash
ROS_DOMAIN_ID=91 ROS_LOG_DIR="$PWD/run/ros_logs" \
  python3 -m pytest -q src/strawberry_greenhouse_sim/test/test_transient_flower_tf.py
```
